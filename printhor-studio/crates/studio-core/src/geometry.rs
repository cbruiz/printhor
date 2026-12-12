//! The machine geometry, edited as the firmware parameters themselves. The postfix of a name is its
//! units: `_WU` World Units, a magnitude of the machine not tied to any point; `_FU` Frame Units, a
//! coordinate relative to the logical origin (X0 Y0 Z0 of the G-code):
//!
//! - `DEFAULT_WORLD_SIZE_FU` (world size): the operating area (printable, machinable or engravable: it depends on the tool), from the
//!   world origin `(0, 0, 0)` in world units
//! - `DEFAULT_WORLD_ORIGIN_WU` (offset to origin): the physical distance from the world origin to the
//!   point of minimum travel, the homing point (where the end-stops at the minimum are)
//! - `DEFAULT_HOME_OFFSET_FU` (home offset, `M206`): where the logical origin of the machine is
//!   (X0 Y0 Z0, the origin of every Frame Units value), from the world origin
//! - `DEFAULT_WORLD_CENTER_FU` (world center): computed, not edited: the center of the world size
//!   box, from the logical origin (`size / 2 - home offset`). The robot kinematics take the G-code
//!   coordinates relative to it; Cartesian and Core-XY only report it
//!
//! So, in world coordinates: the travel starts at the offset to origin, the world size box goes
//! from the world origin to the world size, the navigable world from the offset to origin to the
//! end of the travel (the world size, or the offset to origin plus the world size on an axis homed
//! towards its maximum) plus the margin after the area, and the logical origin is at the home
//! offset. The schematic of the studio draws the navigable world as a box from its corner
//! (0, 0, 0), its minimum (left, front, bottom), and the operating area inside it at the offset to
//! origin. The end-stops are on the faces of the world box (Y min at the back: the side of the
//! switch of a moving bed), lined up with the Z probe point (X and Y at Z 0 of the world, Z at X 0
//! of the world), and the homing point at the corner where their faces meet.
//!
//! Plus one value of the studio only, kept in the configuration ([crate::BuildSpec::geometry]): the
//! **margin after the area**, how far an axis may travel towards a coordinate beyond the world size
//! (the soft bounds, not used by the firmware yet).
//!
//! Coordinates are ENU (East, North, Up), right-handed, seen from the front of the machine, of the
//! tool over the work: X+ to the right, Y+ towards the back of the bed, Z+ up. So the travel minimum
//! is on the left (X), at the front edge of the bed (Y) and at the bottom (Z). On a moving bed
//! printer Y+ brings the bed towards the front, and the Y minimum is the bed at the back.

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

use crate::catalog::ParamValue;
use crate::spec::{BuildSpec, ResolvedSpec};

pub const WORLD_SIZE: &str = "DEFAULT_WORLD_SIZE_FU";
pub const HOMING_POINT: &str = "DEFAULT_WORLD_ORIGIN_WU";
pub const WORLD_CENTER: &str = "DEFAULT_WORLD_CENTER_FU";
pub const HOME_OFFSET: &str = "DEFAULT_HOME_OFFSET_FU";
/// The firmware parameters the geometry editor sets
pub const PARAMS: [&str; 4] = [WORLD_SIZE, HOMING_POINT, HOME_OFFSET, WORLD_CENTER];

/// The input of the geometry editor that is not a firmware parameter (its element id and
/// schematic link): the margin after the area (soft bounds)
pub const MARGIN_MAX: &str = "GEOMETRY_MARGIN_MAX";
pub const INPUTS: [&str; 1] = [MARGIN_MAX];

const XYZ: [&str; 3] = ["x", "y", "z"];

/// Values closer than this are the same (mm): the parameters go through text
const EPS: f64 = 1e-6;

/// The geometry of X, Y and Z, in mm
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Default)]
#[serde(default)]
pub struct GeometryLayout {
    /// `DEFAULT_WORLD_SIZE_FU`: the travel of each axis, the operating area
    pub world_size: [f64; 3],
    /// `DEFAULT_WORLD_ORIGIN_WU`: the offset to origin, the frame coordinate of the travel
    /// minimum
    pub homing_point: [f64; 3],
    /// `DEFAULT_WORLD_CENTER_FU`: the world center, a frame coordinate
    pub world_center: [f64; 3],
    /// `DEFAULT_HOME_OFFSET_FU`: the logical origin (X0 Y0 Z0) from the world origin
    pub home_offset: [f64; 3],
    /// How far each axis may travel beyond the world size, on the maximum side: right (X), back
    /// (Y), top (Z). The soft bounds: not a firmware parameter (not used yet)
    pub margin_max: [f64; 3],
}

impl GeometryLayout {
    /// The frame coordinate of the travel minimum (the minimum corner of the operating area)
    pub fn travel_min(&self) -> [f64; 3] {
        self.homing_point
    }

    /// The frame coordinate of the travel maximum (the maximum corner of the operating area)
    pub fn travel_max(&self) -> [f64; 3] {
        std::array::from_fn(|i| self.homing_point[i] + self.world_size[i])
    }

    /// The center of the bounding box of the frame (the travel): where the world center is by
    /// convention on Cartesian and Core-XY machines
    pub fn travel_center(&self) -> [f64; 3] {
        std::array::from_fn(|i| self.homing_point[i] + self.world_size[i] / 2.0)
    }

    /// The frame coordinate up to which an axis may travel beyond the world size (soft bounds)
    pub fn soft_max(&self) -> [f64; 3] {
        std::array::from_fn(|i| self.travel_max()[i] + self.margin_max[i])
    }

    /// The minimum corner of the world size box, as Frame Units (from the logical origin): the
    /// world origin minus the home offset
    pub fn box_min(&self) -> [f64; 3] {
        std::array::from_fn(|i| -self.home_offset[i])
    }

    /// The maximum corner of the world size box, as Frame Units
    pub fn box_max(&self) -> [f64; 3] {
        std::array::from_fn(|i| self.world_size[i] - self.home_offset[i])
    }

    /// The center of the world size box, as Frame Units: where the world center is by convention
    /// on Cartesian and Core-XY machines
    pub fn box_center(&self) -> [f64; 3] {
        std::array::from_fn(|i| self.world_size[i] / 2.0 - self.home_offset[i])
    }

    /// The minimum corner of the printable area the tool reaches, as Frame Units: the world size box
    /// (the bed) within the travel. The travel starts at the homing point, usually off the bed (the
    /// end-stops on the left of it and in front of it: a negative offset to origin)
    pub fn reachable_min(&self) -> [f64; 3] {
        std::array::from_fn(|i| self.box_min()[i].max(self.travel_min()[i]))
    }

    /// The maximum corner of the printable area the tool reaches (see [Self::reachable_min])
    pub fn reachable_max(&self) -> [f64; 3] {
        std::array::from_fn(|i| self.box_max()[i].min(self.travel_max()[i]))
    }

    /// The value of a firmware parameter of the layout
    pub fn param(&self, name: &str) -> Option<[f64; 3]> {
        match name {
            WORLD_SIZE => Some(self.world_size),
            HOMING_POINT => Some(self.homing_point),
            WORLD_CENTER => Some(self.world_center),
            HOME_OFFSET => Some(self.home_offset),
            _ => None,
        }
    }

    /// The problems of the values (the axes the build has): empty when valid
    pub fn problems(&self, axes: [bool; 3]) -> Vec<String> {
        let mut out = Vec::new();
        for i in (0..3).filter(|i| axes[*i]) {
            let axis = XYZ[i].to_uppercase();
            // Not a number fails too
            if self.world_size[i].is_nan() || self.world_size[i] <= 0.0 {
                out.push(crate::t!("The world size of {axis} must be greater than 0", axis = axis.clone()));
            }
            if self.margin_max[i].is_nan() || self.margin_max[i] < 0.0 {
                out.push(crate::t!("The margin after the area of {axis} cannot be negative", axis = axis.clone()));
            }
            if !self.homing_point[i].is_finite() || !self.world_center[i].is_finite() || !self.home_offset[i].is_finite() {
                out.push(crate::t!("The offset to origin, the home offset and the world center of {axis} must be numbers", axis = axis));
            }
        }
        out
    }
}

/// Formats a value for a parameter override: no exponent, at most 4 decimals, no trailing zeros
fn number(v: f64) -> String {
    let text = format!("{v:.4}");
    let text = text.trim_end_matches('0').trim_end_matches('.');
    if text == "-0" { "0".into() } else { text.into() }
}

impl ResolvedSpec<'_> {
    /// Which of X, Y, Z the build has
    pub fn xyz(&self) -> [bool; 3] {
        let axes = self.axes();
        XYZ.map(|a| axes.contains(&a))
    }

    fn xyz_values(&self, name: &str, defaults: bool) -> [f64; 3] {
        let values: BTreeMap<String, f64> = if defaults {
            match self.catalog.param(name).and_then(|p| self.default_value(p)) {
                Some(ParamValue::Vector(v)) => v.into_iter().filter_map(|(a, t)| crate::spec::parse_number(&t).map(|n| (a, n))).collect(),
                _ => BTreeMap::new(),
            }
        } else {
            self.vector(name)
        };
        XYZ.map(|a| values.get(a).copied().unwrap_or(0.0))
    }

    fn layout_of(&self, defaults: bool, margin_max: [f64; 3]) -> GeometryLayout {
        GeometryLayout {
            world_size: self.xyz_values(WORLD_SIZE, defaults),
            homing_point: self.xyz_values(HOMING_POINT, defaults),
            world_center: self.xyz_values(WORLD_CENTER, defaults),
            home_offset: self.xyz_values(HOME_OFFSET, defaults),
            margin_max,
        }
    }

    /// The geometry of this build: the parameters, plus the margin after the area of the
    /// configuration (none by default)
    pub fn geometry_layout(&self) -> GeometryLayout {
        self.layout_of(false, self.spec.geometry.map(|g| g.margin_max).unwrap_or_default())
    }

    /// The geometry of the board defaults (no override, no margin after the area)
    pub fn default_geometry_layout(&self) -> GeometryLayout {
        self.layout_of(true, [0.0; 3])
    }

    /// Whether the build compiles the geometry parameters (the motion of a machine)
    pub fn has_geometry(&self) -> bool {
        [WORLD_SIZE, HOMING_POINT, WORLD_CENTER].iter().all(|n| self.params().iter().any(|p| p.name == *n))
    }
}

/// The X, Y where the probe touches the bed to home Z (`DEFAULT_Z_PROBE_POINT_FU`)
pub const Z_PROBE_POINT: &str = "DEFAULT_Z_PROBE_POINT_FU";

impl ResolvedSpec<'_> {
    /// What the firmware takes for an axis of the Z probe point without a value: the center of its
    /// travel (offset to origin + world size / 2), as text, for X and Y
    pub fn z_probe_point_default(&self) -> BTreeMap<String, String> {
        let center = self.geometry_layout().travel_center();
        let axes = self.xyz();
        (0..2).filter(|i| axes[*i]).map(|i| (XYZ[i].to_string(), number(center[i]))).collect()
    }

    /// The Z probe point of this build (X, Y): the override, else the center of the travel
    pub fn z_probe_point(&self) -> [f64; 2] {
        let defaults = self.z_probe_point_default();
        let values = self.vector(Z_PROBE_POINT);
        [0, 1].map(|i| {
            values
                .get(XYZ[i])
                .copied()
                .or_else(|| defaults.get(XYZ[i]).and_then(|t| crate::spec::parse_number(t)))
                .unwrap_or(0.0)
        })
    }
}

impl BuildSpec {
    /// Sets the geometry: its parameters (the axes the build has, overridden only where they differ
    /// from the board defaults; the other axes are kept), and keeps the margin after the area (only
    /// when there is one)
    pub fn set_geometry(&mut self, r: &ResolvedSpec, layout: GeometryLayout) {
        // The world center is not edited: always the center of the world size box
        let layout = GeometryLayout { world_center: layout.box_center(), ..layout };
        let axes = r.xyz();
        for name in PARAMS.into_iter().filter(|n| r.params().iter().any(|p| p.name == *n)) {
            let values = layout.param(name).expect("a parameter of the layout");
            let defaults = r.xyz_values(name, true);
            let has_default = |axis: &str| matches!(r.catalog.param(name).and_then(|p| r.default_value(p)), Some(ParamValue::Vector(v)) if v.contains_key(axis));
            let mut over = match self.overrides.remove(name) {
                Some(ParamValue::Vector(v)) => v,
                _ => BTreeMap::new(),
            };
            for (i, axis) in XYZ.iter().enumerate().filter(|(i, _)| axes[*i]) {
                if has_default(axis) && (values[i] - defaults[i]).abs() < EPS {
                    over.remove(*axis);
                } else {
                    over.insert(axis.to_string(), number(values[i]));
                }
            }
            if !over.is_empty() {
                self.overrides.insert(name.to_string(), ParamValue::Vector(over));
            }
        }
        self.geometry = layout.margin_max.iter().any(|m| m.abs() > EPS).then_some(GeometryLayout { margin_max: layout.margin_max, ..Default::default() });
    }

    /// Back to the board defaults: the parameters and the margin after the area
    pub fn reset_geometry(&mut self) {
        self.geometry = None;
        for name in PARAMS {
            self.overrides.remove(name);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::catalog::Catalog;

    fn real_catalog() -> Catalog {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../catalog/catalog.json");
        Catalog::from_json(&std::fs::read_to_string(path).expect("catalog.json")).expect("a valid catalog")
    }

    #[test]
    fn travel_and_center() {
        // An Ender-3: the travel starts 17.3 mm left and 21 mm in front of X0 Y0
        let layout = GeometryLayout { world_size: [237.3, 241.0, 220.0], homing_point: [-17.3, -21.0, 0.0], world_center: [0.0; 3], home_offset: [0.0; 3], margin_max: [5.0, 0.0, 10.0] };
        assert_eq!(layout.travel_min(), [-17.3, -21.0, 0.0]);
        assert_eq!(layout.travel_max(), [220.0, 220.0, 220.0]);
        let c = layout.travel_center();
        assert!((c[0] - 101.35).abs() < 1e-9 && c[1] == 99.5 && c[2] == 110.0);
        assert_eq!(layout.soft_max(), [225.0, 220.0, 230.0]);
        assert_eq!(layout.param(WORLD_CENTER), Some([0.0; 3]));
        assert_eq!(layout.param(MARGIN_MAX), None);
        // The world size box as Frame Units: from the logical origin, at the home offset
        let shifted = GeometryLayout { home_offset: [5.0, 0.0, 0.0], ..layout };
        assert_eq!((shifted.box_min(), shifted.box_max()), ([-5.0, 0.0, 0.0], [232.3, 241.0, 220.0]));
        assert_eq!(shifted.box_center(), [113.65, 120.5, 110.0]);
        // The printable area it reaches: the bed within the travel
        assert_eq!((layout.reachable_min(), layout.reachable_max()), ([0.0; 3], [220.0, 220.0, 220.0]));
        // A P3Steel: a 220 mm bed, the end-stops 18.2 mm left and 21 mm in front of it. The travel
        // (from the end-stops, as long as the bed) misses the right and the back of the bed
        let p3steel = GeometryLayout { world_size: [220.0; 3], homing_point: [-18.2, -21.0, 0.0], ..Default::default() };
        let (lo, hi) = (p3steel.reachable_min(), p3steel.reachable_max());
        assert_eq!(lo, [0.0; 3]);
        assert!((hi[0] - 201.8).abs() < 1e-9 && hi[1] == 199.0 && hi[2] == 220.0, "{hi:?}");
    }

    #[test]
    fn sets_the_parameters_and_keeps_the_margin_after_the_area() {
        let catalog = real_catalog();
        let mut spec = BuildSpec::new("skr_mini_e3_v3", "skr_mini_e3_v3");
        spec.set_purpose(&catalog, crate::machine::Purpose::Fdm);
        let r = spec.clone();
        let r = r.resolve(&catalog).unwrap();
        // The board defaults: the parameters themselves, no margin after the area
        let default = r.default_geometry_layout();
        assert_eq!(r.geometry_layout(), default);
        assert_eq!(default.homing_point, [-17.3, -21.0, 0.0]);
        assert_eq!(default.margin_max, [0.0; 3]);
        // The center of the world size box by convention
        assert_eq!(default.world_center, default.box_center());
        assert_eq!(default.home_offset, [0.0; 3]);
        // A taller Z: only the Z size is overridden
        let layout = GeometryLayout { world_size: [default.world_size[0], default.world_size[1], 235.0], ..default };
        spec.set_geometry(&r, layout);
        assert_eq!(spec.overrides[WORLD_SIZE], ParamValue::Vector([("z".to_string(), "235".to_string())].into()));
        assert!(!spec.overrides.contains_key(HOMING_POINT));
        // The world center follows: the Z center of the box
        assert_eq!(spec.overrides[WORLD_CENTER], ParamValue::Vector([("z".to_string(), "117.5".to_string())].into()));
        assert!(spec.geometry.is_none());
        let r = spec.resolve(&catalog).unwrap();
        let layout = GeometryLayout { world_center: layout.box_center(), ..layout };
        assert_eq!(r.geometry_layout(), layout);
        assert_eq!(r.vector(WORLD_SIZE)["z"], 235.0);
        // The offset to origin, the world center and the margin after the area
        // (any world center given is replaced by the computed one)
        let layout = GeometryLayout { homing_point: [-20.0, -21.0, 0.0], world_center: [0.0, 0.0, 0.0], home_offset: [0.0, 3.0, 0.0], margin_max: [0.0, 0.0, 15.0], ..layout };
        let mut spec2 = spec.clone();
        spec2.set_geometry(&r, layout);
        let r2 = spec2.resolve(&catalog).unwrap();
        assert_eq!(r2.vector(HOMING_POINT)["x"], -20.0);
        assert_eq!(r2.vector(HOME_OFFSET)["y"], 3.0);
        // The world center: the center of the world size box, from the logical origin
        assert_eq!(r2.vector(WORLD_CENTER)["y"], default.world_size[1] / 2.0 - 3.0);
        assert_eq!(r2.geometry_layout(), GeometryLayout { world_center: layout.box_center(), ..layout });
        assert_eq!(spec2.geometry.map(|g| g.margin_max), Some([0.0, 0.0, 15.0]));
        // Back to the defaults
        spec2.reset_geometry();
        assert!(spec2.geometry.is_none() && !spec2.overrides.contains_key(WORLD_SIZE) && !spec2.overrides.contains_key(HOMING_POINT));
    }

    #[test]
    fn an_old_saved_layout_keeps_its_margin_after_the_area() {
        // The layout of the configurations saved before: printable area, margins and origin
        let old = r#"{"printable":[220,220,250],"margin_min":[17.3,21,0],"margin_max":[5,0,0],"origin":[0,0,0]}"#;
        let layout: GeometryLayout = serde_json::from_str(old).unwrap();
        assert_eq!(layout.margin_max, [5.0, 0.0, 0.0]);
    }

    #[test]
    fn the_z_probe_point_defaults_to_the_center_of_the_travel() {
        let catalog = real_catalog();
        let mut spec = BuildSpec::new("skr_mini_e3_v3", "skr_mini_e3_v3");
        spec.set_purpose(&catalog, crate::machine::Purpose::Fdm);
        let r = spec.resolve(&catalog).unwrap();
        assert!(r.has_feature("with-probe") && r.params().iter().any(|p| p.name == Z_PROBE_POINT));
        // The fallback of an axis without a value, the center of the travel: X -17.3 .. 202.7 and
        // Y -21 .. 199 (220 x 220 from the homing point), centers 92.7 and 89
        let layout = r.geometry_layout();
        assert_eq!(layout.travel_center()[..2], [92.7, 89.0]);
        assert_eq!(r.z_probe_point_default(), [("x".to_string(), "92.7".to_string()), ("y".to_string(), "89".to_string())].into());
        // The board sets its own point (110, 110): it wins over the fallback
        assert_eq!(r.z_probe_point(), [110.0, 110.0]);
        // An override wins over the board, axis by axis
        spec.overrides.insert(Z_PROBE_POINT.into(), ParamValue::Vector([("x".to_string(), "100".to_string())].into()));
        let r = spec.resolve(&catalog).unwrap();
        assert_eq!(r.z_probe_point(), [100.0, 110.0]);
        // Without a probe the parameter is not compiled
        spec.set_feature(&catalog, "with-probe", false);
        let r = spec.resolve(&catalog).unwrap();
        assert!(!r.params().iter().any(|p| p.name == Z_PROBE_POINT));
        // A board without a point of its own (printhor's default has no value): the center of the
        // travel, as the firmware takes it
        let mut mks = BuildSpec::new("mks_robin_nano_v3_1", "mks_robin_nano_fdm");
        mks.set_feature(&catalog, "with-probe", true);
        let r = mks.resolve(&catalog).unwrap();
        assert!(r.params().iter().any(|p| p.name == Z_PROBE_POINT));
        let center = r.geometry_layout().travel_center();
        assert_eq!(r.z_probe_point(), [center[0], center[1]]);
    }

    #[test]
    fn problems() {
        let bad = GeometryLayout { world_size: [0.0, 200.0, 200.0], margin_max: [0.0, -1.0, 0.0], ..Default::default() };
        assert_eq!(bad.problems([true; 3]).len(), 2);
        assert!(bad.problems([false, false, true]).is_empty());
    }
}
