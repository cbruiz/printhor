//! The runtime settings script: the G-code that applies the configured values to a running
//! printhor (over the serial console, or from the SD card) and saves them (`M500`, boards with
//! `with-eeprom`).
//!
//! Only part of the build-time parameters has a runtime command (see [RUNTIME_SETTINGS]); the rest
//! (world size, homing point...) needs a new firmware.
//!
//! Marlin compatibility: Marlin's "jerk" (`M205 X Y Z E`, mm/s) is the largest instantaneous speed
//! change, printhor's corner speed change (`M205 X` or `Y`, one value: the script sets both). The
//! jerk of printhor's S-curve profile (mm/s³) has no Marlin counterpart: it is set with `M800` (a
//! code Marlin does not use), per axis.

use crate::spec::ResolvedSpec;

/// A parameter settable at runtime
#[derive(Clone, Copy, Debug)]
pub struct RuntimeSetting {
    /// The G-code (`M203`)
    pub code: &'static str,
    /// The parameter it sets
    pub param: &'static str,
    /// Feature of the firmware the command needs (besides `with-motion`)
    pub feature: Option<&'static str>,
    /// The words that take the value of a scalar parameter (a vector one: its axes)
    pub words: &'static [&'static str],
    pub comment: &'static str,
}

/// The runtime commands of printhor for the board defaults. `M92` is special: it takes the total
/// steps per unit (`DEFAULT_UNITS_PER_WU` × `DEFAULT_MICRO_STEPS_PER_AXIS`), see [settings_gcode]
pub const RUNTIME_SETTINGS: &[RuntimeSetting] = &[
    RuntimeSetting { code: "M92", param: "DEFAULT_UNITS_PER_WU", feature: None, words: &[], comment: "steps per unit (full steps × micro-steps)" },
    RuntimeSetting { code: "M203", param: "DEFAULT_MAX_SPEED_PS", feature: None, words: &[], comment: "max speed (units/s)" },
    RuntimeSetting { code: "M201", param: "DEFAULT_MAX_ACCEL_PS", feature: None, words: &[], comment: "max acceleration (units/s²)" },
    // M205 X Y: the corner speed change, as Marlin's classic jerk of X and Y
    RuntimeSetting { code: "M205", param: "DEFAULT_CORNER_SPEED_CHANGE_PS", feature: None, words: &["x", "y"], comment: "corner speed change (units/s), Marlin's classic jerk" },
    RuntimeSetting { code: "M800", param: "DEFAULT_MAX_JERK_PS", feature: None, words: &[], comment: "S-curve jerk (units/s³)" },
    RuntimeSetting { code: "M851", param: "DEFAULT_PROBE_OFFSET_FU", feature: Some("with-probe"), words: &[], comment: "probe offset (units)" },
    RuntimeSetting { code: "M218", param: "DEFAULT_LASER_SPINDLE_OFFSET_FU", feature: Some("with-laser-or-spindle"), words: &[], comment: "laser/spindle tool offset from the probe, or the nozzle without one (units)" },
    RuntimeSetting { code: "M907", param: "TRINAMIC_RUN_CURRENT_MA", feature: Some("with-trinamic"), words: &[], comment: "motor run current (mA)" },
    // M200 L alone: the volumetric extrusion (S) and the filament diameter (D) are kept
    RuntimeSetting { code: "M200", param: "DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT", feature: Some("with-volumetric-extrusion"), words: &["l"], comment: "volumetric flow limit (units³/s, 0: unlimited)" },
];

/// The PID of each heater on a running board: its command and its parameters (Kp, Ki, Kd)
pub const PID_SETTINGS: &[(&str, [&str; 3], &str)] = &[
    ("M301", ["HOT_END_PID_KP", "HOT_END_PID_KI", "HOT_END_PID_KD"], "hot-end PID"),
    ("M301 E1", ["HOT_END_1_PID_KP", "HOT_END_1_PID_KI", "HOT_END_1_PID_KD"], "hot-end T1 PID"),
    ("M301 E2", ["HOT_END_2_PID_KP", "HOT_END_2_PID_KI", "HOT_END_2_PID_KD"], "hot-end T2 PID"),
    ("M301 E3", ["HOT_END_3_PID_KP", "HOT_END_3_PID_KI", "HOT_END_3_PID_KD"], "hot-end T3 PID"),
    ("M304", ["HOT_BED_PID_KP", "HOT_BED_PID_KI", "HOT_BED_PID_KD"], "bed PID"),
    ("M309", ["CHAMBER_PID_KP", "CHAMBER_PID_KI", "CHAMBER_PID_KD"], "chamber PID"),
];

/// The runtime command of a parameter, if it has one (the micro-steps reach `M92` too)
pub fn runtime_code(param: &str) -> Option<&'static str> {
    if param == "DEFAULT_MICRO_STEPS_PER_AXIS" {
        return Some("M92");
    }
    RUNTIME_SETTINGS
        .iter()
        .find(|s| s.param == param)
        .map(|s| s.code)
        .or_else(|| PID_SETTINGS.iter().find(|(_, params, _)| params.contains(&param)).map(|(code, _, _)| *code))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SettingsScope {
    /// Every runtime setting, with its value in this build
    All,
    /// Only the settings whose parameters the specification overrides
    Changed,
}

/// Formats a number for G-code: no exponent, at most 4 decimals, no trailing zeros
pub fn gcode_number(value: f64) -> String {
    let text = format!("{value:.4}");
    let text = text.trim_end_matches('0').trim_end_matches('.');
    if text == "-0" { "0".to_string() } else { text.to_string() }
}

/// The settings script of a build
pub fn settings_gcode(r: &ResolvedSpec, scope: SettingsScope) -> String {
    let mut out = String::new();
    let title = if r.spec.name.is_empty() { r.board.label.clone() } else { format!("{} — {}", r.spec.name, r.board.label) };
    out.push_str(&format!("; Printhor Studio settings: {title} ({})\n", r.profile.label));
    out.push_str(&format!(
        "; printhor {}{}\n",
        r.catalog.source.version,
        r.catalog.source.git_rev.as_deref().map(|rev| format!(" ({})", &rev[..rev.len().min(10)])).unwrap_or_default()
    ));
    let mut lines = 0;
    if r.has_feature("with-motion") {
        let changed = |param: &str| r.spec.overrides.contains_key(param);
        for setting in RUNTIME_SETTINGS {
            if setting.feature.is_some_and(|f| !r.has_feature(f)) {
                continue;
            }
            if r.catalog.param(setting.param).is_none() || !r.params().iter().any(|p| p.name == setting.param) {
                continue;
            }
            let words = if setting.code == "M92" {
                if scope == SettingsScope::Changed && !changed("DEFAULT_UNITS_PER_WU") && !changed("DEFAULT_MICRO_STEPS_PER_AXIS") {
                    continue;
                }
                let micro = r.vector("DEFAULT_MICRO_STEPS_PER_AXIS");
                r.vector("DEFAULT_UNITS_PER_WU")
                    .into_iter()
                    .filter_map(|(axis, units)| micro.get(&axis).map(|m| (axis, units * m)))
                    .collect::<Vec<_>>()
            } else {
                if scope == SettingsScope::Changed && !changed(setting.param) {
                    continue;
                }
                let param = r.catalog.param(setting.param).unwrap();
                if param.is_vector() {
                    r.vector(setting.param).into_iter().collect()
                } else {
                    r.scalar(setting.param)
                        .map(|v| setting.words.iter().map(|w| (w.to_string(), v)).collect())
                        .unwrap_or_default()
                }
            };
            if words.is_empty() {
                continue;
            }
            let words: Vec<String> = ordered(words)
                .into_iter()
                .map(|(axis, v)| format!("{}{}", axis.to_uppercase(), gcode_number(v)))
                .collect();
            out.push_str(&format!("{} {} ; {}\n", setting.code, words.join(" "), setting.comment));
            lines += 1;
        }
    }
    // The PID of each heater: an extra hot-end follows the first one unless set
    let in_build: Vec<&str> = r.params().iter().map(|p| p.name.as_str()).collect();
    let changed = |name: &str| {
        r.spec.overrides.contains_key(name)
            || r.catalog.param(name).and_then(|p| p.inherits.as_deref()).is_some_and(|first| r.spec.overrides.contains_key(first))
    };
    for (code, params, comment) in PID_SETTINGS {
        if !params.iter().all(|p| in_build.contains(p)) || (scope == SettingsScope::Changed && !params.iter().any(|p| changed(p))) {
            continue;
        }
        if let [Some(p), Some(i), Some(d)] = params.map(|n| r.scalar(n)) {
            out.push_str(&format!("{code} P{} I{} D{} ; {comment}\n", gcode_number(p), gcode_number(i), gcode_number(d)));
            lines += 1;
        }
    }
    if lines == 0 {
        out.push_str("; Nothing to apply at runtime\n");
        return out;
    }
    if r.has_feature("with-eeprom") {
        out.push_str("M500 ; save to the EEPROM\n");
    } else {
        out.push_str("; No EEPROM in this build: these settings last until the next reset\n");
    }
    out.push_str("M503 ; report the settings\n");
    out
}

/// Axis words in printhor's order (E first, then X Y Z...), as `M503` prints them
fn ordered(mut words: Vec<(String, f64)>) -> Vec<(String, f64)> {
    let position = |axis: &str| crate::catalog::AXES.iter().position(|a| *a == axis).unwrap_or(usize::MAX);
    words.sort_by_key(|(axis, _)| position(axis));
    words
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::catalog::ParamValue;
    use crate::spec::BuildSpec;
    use crate::spec::tests::catalog;

    #[test]
    fn formats_numbers() {
        assert_eq!(gcode_number(80.0), "80");
        assert_eq!(gcode_number(-4.8), "-4.8");
        assert_eq!(gcode_number(0.125), "0.125");
        assert_eq!(gcode_number(1.0 / 3.0), "0.3333");
        assert_eq!(gcode_number(-0.00001), "0");
    }

    #[test]
    fn all_settings_of_an_fdm_build() {
        let catalog = catalog();
        let spec = BuildSpec::new("test", "test_board_fdm");
        let r = spec.resolve(&catalog).unwrap();
        let script = settings_gcode(&r, SettingsScope::All);
        assert!(script.contains("M92 E400 X80 Y80 Z400 ;"), "{script}");
        assert!(script.contains("M203 E100 X500 Y500 Z20 ;"), "{script}");
        assert!(script.contains("M201 E3000 X3000 Y3000 Z500 ;"), "{script}");
        assert!(script.contains("M205 X7 Y7 ;"), "{script}");
        assert!(script.contains("M800 E200000 X40000 Y40000 Z2000 ;"), "{script}");
        assert!(script.contains("M851 X33 Y-4 Z-4.8 ;"), "{script}");
        // No with-trinamic in this build
        assert!(!script.contains("M907"), "{script}");
        assert!(script.contains("M500"), "{script}");
        assert!(script.ends_with("M503 ; report the settings\n"), "{script}");
    }

    #[test]
    fn only_the_changed_settings() {
        let catalog = catalog();
        let mut spec = BuildSpec::new("test", "test_board");
        let r = spec.resolve(&catalog).unwrap();
        assert!(settings_gcode(&r, SettingsScope::Changed).contains("Nothing to apply"));

        spec.overrides.insert(
            "DEFAULT_MICRO_STEPS_PER_AXIS".into(),
            ParamValue::Vector([("x".to_string(), "16".to_string())].into()),
        );
        let r = spec.resolve(&catalog).unwrap();
        let script = settings_gcode(&r, SettingsScope::Changed);
        assert!(script.contains("M92 X160 Y80 Z400 ;"), "{script}");
        assert!(!script.contains("M203"), "{script}");
        // No EEPROM in this profile
        assert!(!script.contains("M500") && script.contains("until the next reset"), "{script}");
    }

    /// The PID of each heater of the build: the extra hot-ends follow the first one unless set
    #[test]
    fn the_pids() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../catalog/catalog.json");
        let catalog = crate::Catalog::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
        let mut spec = BuildSpec::new("mks_robin_nano_v3_1", "mks_robin_nano_fdm");
        let script = settings_gcode(&spec.resolve(&catalog).unwrap(), SettingsScope::All);
        assert!(script.contains("M301 P21.73 I1.54 D76.55 ; hot-end PID\n") && script.contains("M304 P462.1 I85.47 D624.59 ;"), "{script}");
        assert!(!script.contains("M301 E1") && !script.contains("M309"), "{script}");
        // Two extruders: T1 takes the PID of the first one, changed with it
        spec.overrides.insert("NUM_EXTRUDERS".into(), ParamValue::Scalar("2".into()));
        spec.overrides.insert("HOT_END_PID_KP".into(), ParamValue::Scalar("30".into()));
        let r = spec.resolve(&catalog).unwrap();
        let script = settings_gcode(&r, SettingsScope::Changed);
        assert!(script.contains("M301 P30 I1.54 D76.55 ;") && script.contains("M301 E1 P30 I1.54 D76.55 ;"), "{script}");
        assert!(!script.contains("M304") && !script.contains("M301 E2"), "{script}");
        // Its own
        spec.overrides.insert("HOT_END_1_PID_KD".into(), ParamValue::Scalar("90".into()));
        let r = spec.resolve(&catalog).unwrap();
        assert!(settings_gcode(&r, SettingsScope::Changed).contains("M301 E1 P30 I1.54 D90 ;"));
        assert_eq!(r.env().unwrap().get("HOT_END_1_PID_KP").map(String::as_str), Some("30.0"));
        assert_eq!(runtime_code("HOT_END_1_PID_KI"), Some("M301 E1"));
        assert_eq!(runtime_code("CHAMBER_PID_KD"), Some("M309"));
    }

    /// The volumetric flow limit: `M200 L` (the mode and the diameter kept), with a volumetric build
    #[test]
    fn the_flow_limit() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../catalog/catalog.json");
        let catalog = crate::Catalog::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
        let mut spec = BuildSpec::new("skr_mini_e3_v3", "skr_mini_e3_v3");
        spec.set_purpose(&catalog, crate::machine::Purpose::Fdm);
        let r = spec.resolve(&catalog).unwrap();
        assert!(r.has_feature("with-volumetric-extrusion"));
        assert!(r.has_feature("with-eeprom"));
        assert!(settings_gcode(&r, SettingsScope::All).contains("M200 L0 ; volumetric flow limit"));
        assert!(!settings_gcode(&r, SettingsScope::Changed).contains("M200"));
        spec.overrides.insert("DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT".into(), ParamValue::Scalar("14.5".into()));
        let r = spec.resolve(&catalog).unwrap();
        let script = settings_gcode(&r, SettingsScope::Changed);
        assert!(script.contains("M200 L14.5 ;") && script.contains("M500"), "{script}");
        assert_eq!(r.env().unwrap().get("DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT").map(String::as_str), Some("14.5"));
        // Above what M200 L takes: the firmware does not build
        spec.overrides.insert("DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT".into(), ParamValue::Scalar("25".into()));
        assert!(crate::validate::validate(&catalog, &spec).iter().any(|i| i.code == "flow-limit"));
        spec.overrides.insert("VOLUMETRIC_EXTRUDER_LIMIT_MAX".into(), ParamValue::Scalar("30".into()));
        assert!(!crate::validate::validate(&catalog, &spec).iter().any(|i| i.code == "flow-limit"));
        // Without volumetric extrusion: no M200
        spec.extra_features.retain(|f| f != "with-volumetric-extrusion");
        spec.removed_features.push("with-volumetric-extrusion".into());
        let r = spec.resolve(&catalog).unwrap();
        assert!(!r.has_feature("with-volumetric-extrusion"));
        assert!(!settings_gcode(&r, SettingsScope::All).contains("M200"));
        assert_eq!(runtime_code("DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT"), Some("M200"));
    }

    #[test]
    fn runtime_codes() {
        assert_eq!(runtime_code("DEFAULT_MAX_SPEED_PS"), Some("M203"));
        assert_eq!(runtime_code("DEFAULT_MICRO_STEPS_PER_AXIS"), Some("M92"));
        assert_eq!(runtime_code("DEFAULT_MAX_JERK_PS"), Some("M800"));
        assert_eq!(runtime_code("DEFAULT_WORLD_SIZE_FU"), None);
    }
}
