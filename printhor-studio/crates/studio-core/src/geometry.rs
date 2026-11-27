//! The machine geometry as the user thinks of it: a **printable area**, the **margins** the axes
//! travel beyond it (to the end-stops, the parking, the clips...) and where the **G-code origin**
//! (`X0 Y0 Z0`) sits in the printable area. The firmware parameters are derived from it:
//!
//! - `DEFAULT_WORLD_SIZE_WU` = printable + min margin + max margin (the travel of each axis)
//! - `DEFAULT_WORLD_HOMING_POINT_WU` = −(min margin + origin): the G-code coordinate of the travel
//!   minimum, where an end-stop at the minimum sits (an end-stop at the maximum: plus the size)
//! - `DEFAULT_WORLD_CENTER_WU` = printable / 2 − origin: the center of the printable area
//!
//! Coordinates are ENU (East, North, Up), right-handed, seen from the front of the machine: X+ to
//! the right, Y+ away (to the back), Z+ up. So the min margins are the left (X), front (Y) and bottom
//! (Z) ones, the max margins the right, back and top ones.
//!
//! Margins and origin cannot be told apart from the three parameters alone (a margin at the minimum
//! and an origin shifted by the same amount give the same homing point), so the layout is kept in
//! the configuration ([crate::BuildSpec::geometry]). Without one (or when the parameters were
//! changed elsewhere), it is reconstructed: the origin at the printable minimum corner, the min
//! margin from the homing point, no max margin.

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

use crate::catalog::ParamValue;
use crate::spec::{BuildSpec, ResolvedSpec};

pub const WORLD_SIZE: &str = "DEFAULT_WORLD_SIZE_WU";
pub const HOMING_POINT: &str = "DEFAULT_WORLD_HOMING_POINT_WU";
pub const WORLD_CENTER: &str = "DEFAULT_WORLD_CENTER_WU";
/// The parameters derived from the layout
pub const DERIVED: [&str; 3] = [WORLD_SIZE, HOMING_POINT, WORLD_CENTER];

/// The inputs of the geometry editor (their element ids and schematic links): not firmware
/// parameters
pub const PRINTABLE: &str = "GEOMETRY_PRINTABLE_AREA";
pub const MARGIN_MIN: &str = "GEOMETRY_MARGIN_MIN";
pub const MARGIN_MAX: &str = "GEOMETRY_MARGIN_MAX";
pub const ORIGIN: &str = "GEOMETRY_GCODE_ORIGIN";
pub const INPUTS: [&str; 4] = [PRINTABLE, MARGIN_MIN, MARGIN_MAX, ORIGIN];

const XYZ: [&str; 3] = ["x", "y", "z"];

/// Values closer than this are the same (mm): the parameters go through text
const EPS: f64 = 1e-6;

/// The geometry of X, Y and Z, in mm
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
pub struct GeometryLayout {
    /// The printable (machinable, engravable) area: what the tool can work on
    pub printable: [f64; 3],
    /// The travel beyond the printable area on the minimum side: left (X), front (Y), bottom (Z)
    pub margin_min: [f64; 3],
    /// The travel beyond the printable area on the maximum side: right (X), back (Y), top (Z)
    pub margin_max: [f64; 3],
    /// Where `X0 Y0 Z0` is, from the minimum corner of the printable area (0, 0, 0: that corner)
    pub origin: [f64; 3],
}

impl GeometryLayout {
    /// The travel of each axis (`DEFAULT_WORLD_SIZE_WU`)
    pub fn world_size(&self) -> [f64; 3] {
        std::array::from_fn(|i| self.printable[i] + self.margin_min[i] + self.margin_max[i])
    }

    /// The G-code coordinate of the travel minimum (`DEFAULT_WORLD_HOMING_POINT_WU`)
    pub fn homing_point(&self) -> [f64; 3] {
        std::array::from_fn(|i| -(self.margin_min[i] + self.origin[i]))
    }

    /// The center of the printable area (`DEFAULT_WORLD_CENTER_WU`)
    pub fn world_center(&self) -> [f64; 3] {
        std::array::from_fn(|i| self.printable[i] / 2.0 - self.origin[i])
    }

    /// The G-code coordinates of the minimum corner of the printable area
    pub fn printable_min(&self) -> [f64; 3] {
        std::array::from_fn(|i| -self.origin[i])
    }

    /// The layout of the parameters, with the origin at the printable minimum corner, the min
    /// margin from the homing point and no max margin (axes without a value: 0)
    pub fn from_params(size: [f64; 3], homing: [f64; 3]) -> GeometryLayout {
        let margin_min: [f64; 3] = std::array::from_fn(|i| (-homing[i]).max(0.0));
        GeometryLayout {
            printable: std::array::from_fn(|i| (size[i] - margin_min[i]).max(0.0)),
            margin_min,
            margin_max: [0.0; 3],
            // A positive homing point: the origin before the printable area
            origin: std::array::from_fn(|i| -homing[i] - margin_min[i]),
        }
    }

    /// Whether it gives these parameters (the axes the build has)
    pub fn matches(&self, size: [f64; 3], homing: [f64; 3], axes: [bool; 3]) -> bool {
        let (s, h) = (self.world_size(), self.homing_point());
        (0..3).all(|i| !axes[i] || ((s[i] - size[i]).abs() < EPS && (h[i] - homing[i]).abs() < EPS))
    }

    /// The problems of the values (the axes the build has): empty when valid
    pub fn problems(&self, axes: [bool; 3]) -> Vec<String> {
        let mut out = Vec::new();
        for i in (0..3).filter(|i| axes[*i]) {
            let axis = XYZ[i].to_uppercase();
            if !(self.printable[i] > 0.0) {
                out.push(crate::t!("The printable area of {axis} must be greater than 0", axis = axis.clone()));
            }
            if !(self.margin_min[i] >= 0.0) || !(self.margin_max[i] >= 0.0) {
                out.push(crate::t!("The margins of {axis} cannot be negative", axis = axis.clone()));
            }
            if !self.origin[i].is_finite() {
                out.push(crate::t!("The G-code origin of {axis} must be a number", axis = axis));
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

    /// The geometry layout of this build: the saved one when it still gives the parameters, else
    /// reconstructed from them
    pub fn geometry_layout(&self) -> GeometryLayout {
        let (size, homing) = (self.xyz_values(WORLD_SIZE, false), self.xyz_values(HOMING_POINT, false));
        match self.spec.geometry {
            Some(layout) if layout.matches(size, homing, self.xyz()) => layout,
            _ => GeometryLayout::from_params(size, homing),
        }
    }

    /// The layout of the board defaults (no override)
    pub fn default_geometry_layout(&self) -> GeometryLayout {
        GeometryLayout::from_params(self.xyz_values(WORLD_SIZE, true), self.xyz_values(HOMING_POINT, true))
    }

    /// Whether the build compiles the geometry parameters (the motion of a machine)
    pub fn has_geometry(&self) -> bool {
        DERIVED.iter().all(|n| self.params().iter().any(|p| p.name == *n))
    }
}

/// The X, Y where the probe touches the bed to home Z (`DEFAULT_Z_PROBE_POINT_WU`)
pub const Z_PROBE_POINT: &str = "DEFAULT_Z_PROBE_POINT_WU";

impl ResolvedSpec<'_> {
    /// What the firmware takes for an axis of the Z probe point without a value: the center of its
    /// travel (homing point + world size / 2), as text, for X and Y
    pub fn z_probe_point_default(&self) -> BTreeMap<String, String> {
        let (size, homing) = (self.xyz_values(WORLD_SIZE, false), self.xyz_values(HOMING_POINT, false));
        let axes = self.xyz();
        (0..2).filter(|i| axes[*i]).map(|i| (XYZ[i].to_string(), number(homing[i] + size[i] / 2.0))).collect()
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
    /// Sets the geometry layout: keeps it, and sets the derived parameters (the axes the build has,
    /// overridden only where they differ from the board defaults; the other axes are kept)
    pub fn set_geometry(&mut self, r: &ResolvedSpec, layout: GeometryLayout) {
        let axes = r.xyz();
        let derived = [(WORLD_SIZE, layout.world_size()), (HOMING_POINT, layout.homing_point()), (WORLD_CENTER, layout.world_center())];
        for (name, values) in derived {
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
        self.geometry = Some(layout);
    }

    /// Back to the board defaults: the layout and the derived parameters
    pub fn reset_geometry(&mut self) {
        self.geometry = None;
        for name in DERIVED {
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
    fn derives_the_parameters() {
        // An Ender-3: 220 × 220 × 250, the end-stops 17.3 mm left and 21 mm in front of the bed
        let layout = GeometryLayout { printable: [220.0, 220.0, 250.0], margin_min: [17.3, 21.0, 0.0], margin_max: [5.0, 0.0, 10.0], origin: [0.0; 3] };
        assert_eq!(layout.world_size(), [242.3, 241.0, 260.0]);
        assert_eq!(layout.homing_point(), [-17.3, -21.0, 0.0]);
        assert_eq!(layout.world_center(), [110.0, 110.0, 125.0]);
        // The origin at the center of the bed (a CNC): X0 Y0 there
        let centered = GeometryLayout { origin: [110.0, 110.0, 0.0], ..layout };
        assert_eq!(centered.homing_point(), [-127.3, -131.0, 0.0]);
        assert_eq!(centered.world_center(), [0.0, 0.0, 125.0]);
        assert_eq!(centered.printable_min(), [-110.0, -110.0, 0.0]);
    }

    #[test]
    fn reconstructs_a_layout_from_the_parameters() {
        let layout = GeometryLayout::from_params([237.3, 223.0, 220.0], [-17.3, -21.0, 0.0]);
        assert_eq!(layout.margin_min, [17.3, 21.0, 0.0]);
        assert!((layout.printable[0] - 220.0).abs() < 1e-9 && (layout.printable[1] - 202.0).abs() < 1e-9);
        assert_eq!(layout.origin, [0.0; 3]);
        assert!(layout.matches([237.3, 223.0, 220.0], [-17.3, -21.0, 0.0], [true; 3]));
        // A positive homing point: the origin before the printable area, no margin
        let layout = GeometryLayout::from_params([200.0; 3], [10.0, 0.0, 0.0]);
        assert_eq!((layout.margin_min[0], layout.origin[0]), (0.0, -10.0));
        assert_eq!(layout.homing_point()[0], 10.0);
    }

    #[test]
    fn sets_the_derived_parameters_and_keeps_the_layout() {
        let catalog = real_catalog();
        let mut spec = BuildSpec::new("skr_mini_e3_v3", "skr_mini_e3_v3");
        spec.set_purpose(&catalog, crate::machine::Purpose::Fdm);
        let r = spec.clone();
        let r = r.resolve(&catalog).unwrap();
        // The board defaults: X -17.3..220, Y -21..202, Z 0..220
        let default = r.default_geometry_layout();
        assert_eq!(r.geometry_layout(), default);
        assert_eq!(default.margin_min, [17.3, 21.0, 0.0]);
        // A top margin: only the Z size and center change
        let layout = GeometryLayout { margin_max: [0.0, 0.0, 15.0], ..default };
        spec.set_geometry(&r, layout);
        assert_eq!(spec.overrides[WORLD_SIZE], ParamValue::Vector([("z".to_string(), "235".to_string())].into()));
        assert!(!spec.overrides.contains_key(HOMING_POINT));
        let r = spec.resolve(&catalog).unwrap();
        assert_eq!(r.geometry_layout(), layout);
        assert_eq!(r.vector(WORLD_SIZE)["z"], 235.0);
        // Margins and origin moved together give the same parameters: the saved layout tells them apart
        let shifted = GeometryLayout { margin_min: [7.3, 21.0, 0.0], origin: [10.0, 0.0, 0.0], ..layout };
        let mut spec2 = spec.clone();
        spec2.set_geometry(&r, shifted);
        let r2 = spec2.resolve(&catalog).unwrap();
        assert_eq!(r2.vector(HOMING_POINT)["x"], -17.3);
        assert_eq!(r2.geometry_layout(), shifted);
        // The parameters changed elsewhere: the layout is reconstructed from them
        spec2.overrides.insert(HOMING_POINT.into(), ParamValue::Vector([("x".to_string(), "-5".to_string())].into()));
        let r2 = spec2.resolve(&catalog).unwrap();
        assert_eq!(r2.geometry_layout().margin_min[0], 5.0);
        // Back to the defaults
        spec.reset_geometry();
        assert!(spec.geometry.is_none() && !spec.overrides.contains_key(WORLD_SIZE));
    }

    #[test]
    fn the_z_probe_point_defaults_to_the_center_of_the_travel() {
        let catalog = real_catalog();
        let mut spec = BuildSpec::new("skr_mini_e3_v3", "skr_mini_e3_v3");
        spec.set_purpose(&catalog, crate::machine::Purpose::Fdm);
        let r = spec.resolve(&catalog).unwrap();
        assert!(r.has_feature("with-probe") && r.params().iter().any(|p| p.name == Z_PROBE_POINT));
        // X -17.3 .. 220 and Y -21 .. 202: centers 101.35 and 90.5
        assert_eq!(r.z_probe_point_default(), [("x".to_string(), "101.35".to_string()), ("y".to_string(), "90.5".to_string())].into());
        assert_eq!(r.z_probe_point(), [101.35, 90.5]);
        spec.overrides.insert(Z_PROBE_POINT.into(), ParamValue::Vector([("x".to_string(), "110".to_string())].into()));
        let r = spec.resolve(&catalog).unwrap();
        assert_eq!(r.z_probe_point(), [110.0, 90.5]);
        // Without a probe the parameter is not compiled
        spec.set_feature(&catalog, "with-probe", false);
        let r = spec.resolve(&catalog).unwrap();
        assert!(!r.params().iter().any(|p| p.name == Z_PROBE_POINT));
    }

    #[test]
    fn problems() {
        let bad = GeometryLayout { printable: [0.0, 200.0, 200.0], margin_min: [0.0, -1.0, 0.0], margin_max: [0.0; 3], origin: [0.0; 3] };
        assert_eq!(bad.problems([true; 3]).len(), 2);
        assert!(bad.problems([false, false, true]).is_empty());
    }
}
