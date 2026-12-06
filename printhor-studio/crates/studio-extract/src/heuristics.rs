//! Name heuristics: feature groups, and the group, label, unit and visibility of the parameters.
//! `catalog/params.toml` overrides any of them per parameter.

use studio_core::catalog::{FeatureGroup, ParamGroup};

/// The group of a firmware feature. `board_features`: the features named by the curated board
/// profiles (and the families they include)
pub fn feature_group(name: &str, board_features: &[String]) -> FeatureGroup {
    // `pulsed`: declared, not implemented yet (its build fails on purpose)
    const DEVELOPMENT: [&str; 12] = [
        "perf-bench", "wip-tests", "std", "arch-std", "_arch", "native", "s-plot-bin", "op-count", "mcu-bench",
        "nightly", "default", "pulsed",
    ];
    const DIAGNOSTICS: [&str; 2] = ["motion-metrics", "numerical-robusticity-check"];
    const THERMAL: [&str; 8] = [
        "with-hot-end", "with-hot-bed", "with-chamber", "bypass-hotend", "bypass-hotbed", "adc-is-async",
        "enable_vrefint-with-delay", "without-vref-int",
    ];
    const TOOLS: [&str; 4] = ["with-laser-or-spindle", "with-fan-layer", "with-fan-extra-1", "with-coolant"];
    const STORAGE: [&str; 4] = ["with-sd-card", "sd-card-uses-spi", "with-print-job", "with-eeprom"];
    const COMMUNICATION: [&str; 7] =
        ["with-serial-usb", "with-serial-port-1", "with-serial-port-2", "with-spi", "with-i2c", "with-defmt", "with-log"];
    const PERIPHERALS: [&str; 5] = ["with-trinamic", "with-probe", "with-ps-on", "with-ps-on-default-on", "with-endstops"];
    const COMPATIBILITY: [&str; 2] = ["marlin-compat", "grbl-compat"];

    let is_axis = |n: &str| {
        n.strip_prefix("with-")
            .and_then(|r| r.strip_suffix("-axis"))
            .is_some_and(|a| a.len() == 1)
    };

    if DEVELOPMENT.contains(&name) || name.starts_with("integration-test") || name.ends_with("-plot-bin") {
        FeatureGroup::Development
    } else if name.starts_with("float-point-") || name.starts_with("fixed-point-") {
        FeatureGroup::Precision
    } else if is_axis(name) {
        FeatureGroup::Axes
    } else if name.starts_with("with-motion-") && name.ends_with("-kinematics") {
        FeatureGroup::Kinematics
    } else if ["cartessian-", "anthropomorphic", "core-xy", "corexy", "delta-"].iter().any(|p| name.starts_with(p)) {
        FeatureGroup::Machine
    } else if board_features.iter().any(|f| f == name)
        || ["skr_", "mks_", "nucleo", "rp-2040", "rp2040", "esp32"].iter().any(|p| name.starts_with(p))
        || name == "without-bootloader"
    {
        FeatureGroup::Board
    } else if DIAGNOSTICS.contains(&name)
        || ["debug-", "trace-", "verbose-", "assert-"].iter().any(|p| name.starts_with(p))
    {
        FeatureGroup::Diagnostics
    } else if COMPATIBILITY.contains(&name) {
        FeatureGroup::Compatibility
    } else if THERMAL.contains(&name) {
        FeatureGroup::Thermal
    } else if TOOLS.contains(&name) {
        FeatureGroup::Tools
    } else if STORAGE.contains(&name) {
        FeatureGroup::Storage
    } else if COMMUNICATION.contains(&name) {
        FeatureGroup::Communication
    } else if PERIPHERALS.contains(&name) {
        FeatureGroup::Peripherals
    } else if name.starts_with("with-motion")
        || [
            "with-arcs", "with-beziers", "with-mesh-leveling", "with-pressure-advance", "with-input-shaping",
            "with-volumetric-extrusion", "with-firmware-retraction", "with-joint-space-corners", "step-isr-in-ram",
        ]
        .contains(&name)
    {
        FeatureGroup::Motion
    } else {
        FeatureGroup::Peripherals
    }
}

pub fn param_group(name: &str) -> ParamGroup {
    const TIMING: [&str; 5] = [
        "STEP_PLANNER_CLOCK_FREQUENCY",
        "MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY",
        "SEGMENT_QUEUE_SIZE",
        "U_SEGMENT_QUEUE_SIZE",
        "MOTION_BROADCAST_CHANNEL_SIZE",
    ];
    let has = |parts: &[&str]| parts.iter().any(|p| name.contains(p));
    if TIMING.contains(&name) {
        ParamGroup::MotionTiming
    } else if name.contains("UNIT_MAGNITUDE") {
        ParamGroup::Units
    } else if has(&["WORLD_", "PROBE_OFFSET", "HOME_OFFSET"]) {
        ParamGroup::Geometry
    } else if has(&["HOMING", "PROBE", "ENDSTOP", "MESH_LEVELING"]) || name.starts_with("Z_AFTER") {
        ParamGroup::Homing
    } else if has(&["HOT_END", "HOT_BED", "THERM"]) {
        ParamGroup::Thermal
    } else if has(&[
        "SPEED", "ACCEL", "JERK", "UNITS_PER", "MICRO_STEPS", "FEED_RATE", "CORNER", "INPUT_SHAPING", "PRESSURE_ADVANCE",
        "FILAMENT", "RETRACT", "RECOVER",
    ]) {
        ParamGroup::Dynamics
    } else if has(&["TRINAMIC", "SERVO", "INVERT_"]) || name.starts_with("TMC_") {
        ParamGroup::Drivers
    } else if has(&["SERIAL", "SPI_", "I2C", "USB", "BAUD"]) {
        ParamGroup::Communication
    } else {
        ParamGroup::System
    }
}

pub fn param_unit(name: &str) -> Option<&'static str> {
    let unit = if name.contains("UNITS_PER_WU") {
        "full steps/mm"
    } else if name.contains("MICRO_STEPS") {
        "microsteps"
    } else if name.ends_with("_PS") {
        if name.contains("ACCEL") {
            "mm/s²"
        } else if name.contains("JERK") {
            "mm/s³"
        } else {
            "mm/s"
        }
    } else if name.ends_with("_WU") || name.ends_with("_FU") || name.ends_with("_MM") {
        // World Units (a magnitude of the machine) and Frame Units (a coordinate of the frame)
        "mm"
    } else if name.ends_with("_MA") {
        "mA"
    } else if name.ends_with("_MS") {
        "ms"
    } else if name.ends_with("_US") {
        "µs"
    } else if name.ends_with("_MV") {
        "mV"
    } else if name.ends_with("_OHMS") || name.contains("RESISTANCE") {
        "Ω"
    } else if name.contains("PRESSURE_ADVANCE_K") {
        "s"
    } else if (name.contains("FREQUENCY") || name.contains("_FREQ_") || name.ends_with("_HZ") || name == "PROCESSOR_SYS_CK_MHZ")
        && !name.contains("SCALE")
    {
        "Hz"
    } else if name.contains("BAUD") {
        "baud"
    } else if name.ends_with("_BYTES") || name.contains("BUFFER_SIZE") || name.contains("PACKET_SIZE") {
        "bytes"
    } else {
        return None;
    };
    Some(unit)
}

/// "DEFAULT_MAX_SPEED_PS" → "Max speed"
pub fn param_label(name: &str) -> String {
    const ACRONYMS: [&str; 13] =
        ["tmc", "usb", "spi", "i2c", "adc", "psu", "sd", "uart", "pa", "xy", "rx", "tx", "v"];
    let mut base = name.strip_prefix("DEFAULT_").unwrap_or(name);
    for suffix in ["_PS", "_WU", "_FU", "_MA", "_MS", "_US", "_MM", "_MV", "_OHMS", "_BYTES", "_HZ"] {
        if let Some(stripped) = base.strip_suffix(suffix) {
            base = stripped;
            break;
        }
    }
    let words: Vec<String> = base
        .split('_')
        .filter(|w| !w.is_empty())
        .enumerate()
        .map(|(i, w)| {
            let lower = w.to_ascii_lowercase();
            if ACRONYMS.contains(&lower.as_str()) || (i > 0 && lower.len() == 1) {
                w.to_ascii_uppercase()
            } else if i == 0 {
                let mut chars = lower.chars();
                chars.next().map(|c| c.to_ascii_uppercase().to_string() + chars.as_str()).unwrap_or_default()
            } else {
                lower
            }
        })
        .collect();
    words.join(" ")
}

/// Low-level parameters, hidden behind the advanced view
pub fn param_advanced(name: &str) -> bool {
    [
        "HEAP", "STATIC_ALLOC", "BUFFER_SIZE", "PACKET_SIZE", "WATCHDOG", "EVENT_BUS", "CHANNEL_SIZE", "UNIT_MAGNITUDE",
        "PROCESSOR_SYS_CK", "MOTION_READY_TIMEOUT", "ADC_V_REF", "TMC_RETRY", "TMC_CHECK", "SD_CARD_MAX", "I2C_FREQUENCY",
        "SPI_FREQUENCY", "UART_BAUD", "USB",
    ]
    .iter()
    .any(|p| name.contains(p))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn labels() {
        assert_eq!(param_label("DEFAULT_MAX_SPEED_PS"), "Max speed");
        assert_eq!(param_label("DEFAULT_WORLD_SIZE_FU"), "World size");
        assert_eq!(param_label("STEP_PLANNER_CLOCK_FREQUENCY"), "Step planner clock frequency");
        assert_eq!(param_label("TMC_CHECK_PERIOD_MS"), "TMC check period");
        assert_eq!(param_label("SERIAL_USB_PACKET_SIZE"), "Serial USB packet size");
        assert_eq!(param_label("INVERT_E_DIR"), "Invert E dir");
        assert_eq!(param_label("DEFAULT_INPUT_SHAPING_FREQ_X"), "Input shaping freq X");
    }

    #[test]
    fn groups_and_units() {
        assert_eq!(param_group("U_SEGMENT_QUEUE_SIZE"), ParamGroup::MotionTiming);
        assert_eq!(param_group("DEFAULT_PROBE_OFFSET_FU"), ParamGroup::Geometry);
        assert_eq!(param_group("DEFAULT_HOME_OFFSET_FU"), ParamGroup::Geometry);
        assert_eq!(param_unit("DEFAULT_WORLD_CENTER_FU"), Some("mm"));
        assert_eq!(param_group("HOMING_FEED_RATE_PS"), ParamGroup::Homing);
        assert_eq!(param_group("DEFAULT_MICRO_STEPS_PER_AXIS"), ParamGroup::Dynamics);
        assert_eq!(param_group("INVERT_X_DIR"), ParamGroup::Drivers);
        assert_eq!(param_group("HOT_END_THERM_BETA"), ParamGroup::Thermal);
        assert_eq!(param_group("WATCHDOG_TIMEOUT_US"), ParamGroup::System);
        assert_eq!(param_unit("DEFAULT_MAX_ACCEL_PS"), Some("mm/s²"));
        assert_eq!(param_unit("DEFAULT_UNITS_PER_WU"), Some("full steps/mm"));
        assert_eq!(param_unit("HOT_END_THERM_PULL_UP_RESISTANCE"), Some("Ω"));
        assert_eq!(param_unit("SEGMENT_QUEUE_SIZE"), None);
        assert_eq!(param_unit("HOMING_STEP_FREQUENCY_SCALE"), None);
        assert_eq!(param_unit("DEFAULT_INPUT_SHAPING_FREQ_X"), Some("Hz"));
        assert_eq!(param_group("DEFAULT_PRESSURE_ADVANCE_K"), ParamGroup::Dynamics);
        assert_eq!(param_group("DEFAULT_RETRACT_LENGTH_MM"), ParamGroup::Dynamics);
        assert_eq!(param_group("DEFAULT_RECOVER_EXTRA_MM"), ParamGroup::Dynamics);
        assert_eq!(param_group("MESH_LEVELING_POINTS_X"), ParamGroup::Homing);
    }

    #[test]
    fn feature_groups() {
        let boards = vec!["skr_mini_e3_v3".to_string()];
        assert_eq!(feature_group("skr_mini_e3_v3", &boards), FeatureGroup::Board);
        assert_eq!(feature_group("native", &boards), FeatureGroup::Development);
        assert_eq!(feature_group("integration-test-m100", &boards), FeatureGroup::Development);
        assert_eq!(feature_group("with-x-axis", &boards), FeatureGroup::Axes);
        assert_eq!(feature_group("with-motion-core-xy-kinematics", &boards), FeatureGroup::Kinematics);
        assert_eq!(feature_group("with-motion-chaining", &boards), FeatureGroup::Motion);
        assert_eq!(feature_group("cartessian-fdm", &boards), FeatureGroup::Machine);
        // Machine profiles, never a peripheral to pick, whatever their spelling
        assert_eq!(feature_group("corexy-cnc", &boards), FeatureGroup::Machine);
        assert_eq!(feature_group("core-xy-fdm", &boards), FeatureGroup::Machine);
        assert_eq!(feature_group("debug-motion", &boards), FeatureGroup::Diagnostics);
        assert_eq!(feature_group("fixed-point-128-impl", &boards), FeatureGroup::Precision);
        assert_eq!(feature_group("with-hot-end", &boards), FeatureGroup::Thermal);
        assert_eq!(feature_group("with-chamber", &boards), FeatureGroup::Thermal);
    }
}
