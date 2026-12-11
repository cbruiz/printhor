//! Checks of a build specification before building: feature conflicts and requirements, override
//! values, and the motion timing relations of printhor (step clock, sampling frequency, queues).

use serde::{Deserialize, Serialize};

use crate::catalog::{Catalog, FeatureGroup, FIRMWARE_CRATE, ParamValue};
use crate::spec::{BuildSpec, ResolvedSpec, SpecError};

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq, PartialOrd, Ord)]
#[serde(rename_all = "snake_case")]
pub enum Severity {
    /// Blocks the build
    Error,
    /// Builds, but probably not what is wanted
    Warning,
    /// A derived figure worth knowing
    Info,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Issue {
    pub severity: Severity,
    /// Stable identifier of the check (e.g. `step-rate`)
    pub code: String,
    pub message: String,
    /// The parameter concerned, if any
    #[serde(default)]
    pub param: Option<String>,
    /// The feature concerned, if any
    #[serde(default)]
    pub feature: Option<String>,
    /// A document that explains it (an erratum)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub url: Option<String>,
}

impl Issue {
    fn new(severity: Severity, code: &str, message: String) -> Self {
        Issue { severity, code: code.into(), message, param: None, feature: None, url: None }
    }

    fn param(mut self, name: &str) -> Self {
        self.param = Some(name.into());
        self
    }

    fn feature(mut self, name: &str) -> Self {
        self.feature = Some(name.into());
        self
    }
}

/// Feature requirements of printhor (from the comments of its `Cargo.toml`)
pub const REQUIREMENTS: &[(&str, &[&str])] = &[
    ("with-input-shaping", &["with-x-axis", "with-y-axis"]),
    ("with-pressure-advance", &["with-e-axis"]),
    ("with-volumetric-extrusion", &["with-e-axis"]),
    ("with-motion-core", &["with-motion"]),
];

/// Every check. Errors first
pub fn validate(catalog: &Catalog, spec: &BuildSpec) -> Vec<Issue> {
    let resolved = match spec.resolve(catalog) {
        Ok(resolved) => resolved,
        Err(err) => return vec![Issue::new(Severity::Error, "resolve", err.to_string())],
    };
    let mut issues = Vec::new();
    check_features(&resolved, &mut issues);
    check_extruders(&resolved, &mut issues);
    check_overrides(&resolved, &mut issues);
    check_motion(&resolved, &mut issues);
    check_extrusion(&resolved, &mut issues);
    issues.sort_by_key(|i| i.severity);
    issues
}

pub fn has_errors(issues: &[Issue]) -> bool {
    issues.iter().any(|i| i.severity == Severity::Error)
}

fn check_features(r: &ResolvedSpec, issues: &mut Vec<Issue>) {
    // A retired feature is not an error: it is left out (see `RETIRED_FEATURES`)
    for feature in r.spec.extra_features.iter().filter(|f| !crate::spec::RETIRED_FEATURES.contains(&f.as_str())) {
        if r.catalog.feature(feature).is_none() && !r.catalog.crates[FIRMWARE_CRATE].features.contains_key(feature) {
            issues.push(Issue::new(Severity::Error, "unknown-feature", crate::t!("unknown feature `{feature}`", feature = feature)).feature(feature));
        }
    }
    // Conflicts (reported once per pair)
    for feature in &r.catalog.features {
        if !r.has_feature(&feature.name) {
            continue;
        }
        for other in &feature.conflicts {
            if r.has_feature(other) && feature.name < *other {
                issues.push(
                    Issue::new(
                        Severity::Error,
                        "conflict",
                        crate::t!("`{a}` and `{b}` cannot be enabled together", a = feature.name, b = other),
                    )
                    .feature(&feature.name),
                );
            }
        }
    }
    // Exactly one numeric precision
    let precisions: Vec<&str> = r
        .catalog
        .features
        .iter()
        .filter(|f| f.group == FeatureGroup::Precision)
        .map(|f| f.name.as_str())
        .collect();
    if !precisions.is_empty() && !precisions.iter().any(|p| r.has_feature(p)) {
        issues.push(Issue::new(
            Severity::Error,
            "precision",
            crate::t!("a numeric precision is required: one of {precisions}", precisions = precisions.join(", ")),
        ));
    }
    // Qfplib-M0: written for a Cortex-M0/M0+ (the build fails on other cores), under the GPL v2
    if let Some(precision) = r.precision()
        && precision.gpl()
    {
        if !precision.runs_on(r.board) {
            issues.push(
                Issue::new(
                    Severity::Error,
                    "precision-core",
                    crate::t!(
                        "{precision} is written for a Cortex-M0/M0+: it does not build for the {mcu} of this board. \
                         Choose 32-bit float.",
                        precision = precision.label(),
                        mcu = r.board.mcu
                    ),
                )
                .feature(precision.feature()),
            );
        }
        issues.push(
            Issue::new(
                Severity::Info,
                "precision-licence",
                crate::t!(
                    "{precision}: Qfplib-M0 is licensed under the GPL v2, unlike printhor (MIT). A firmware built \
                     with it is GPL v2 as a whole: share its sources under the GPL v2 if you distribute it.",
                    precision = precision.label()
                ),
            )
            .feature(precision.feature()),
        );
    }
    // 64-bit float and 128-bit fixed point: emulated in software on a microcontroller
    if let Some(precision) = r.precision()
        && precision.demanding()
        && !r.board.is_high_performance()
    {
        issues.push(
            Issue::new(
                Severity::Warning,
                "precision-performance",
                crate::t!(
                    "{precision} is only suitable for high-performance boards (double precision in hardware, or a \
                     host computer): on the {mcu} it is emulated in software, much slower and bigger. 32-bit float \
                     is the right choice here.",
                    precision = precision.label(),
                    mcu = r.board.mcu
                ),
            )
            .feature(precision.feature()),
        );
    }
    // Several precisions: printhor compiles the highest one
    let enabled: Vec<&str> = crate::machine::Precision::all_features().filter(|p| r.has_feature(p)).collect();
    if enabled.len() > 1
        && let Some(compiled) = r.precision()
    {
        issues.push(Issue::new(
            Severity::Info,
            "precision-wins",
            crate::t!(
                "Numeric precision: {precision} (`{feature}`); printhor compiles the highest precision enabled ({enabled})",
                precision = compiled.label(),
                feature = compiled.feature(),
                enabled = enabled.join(", ")
            ),
        ));
    }
    // Declared by the board crate, but not working on this board yet
    for (feature, reason) in &r.board.broken_features {
        if r.has_feature(feature) {
            issues.push(
                Issue::new(
                    Severity::Error,
                    "broken-feature",
                    crate::t!("`{feature}` does not build on this board: {reason}", feature = feature, reason = crate::i18n::tr(reason)),
                )
                .feature(feature),
            );
        }
    }
    // Two features that share a pin or a timer on this board
    for conflict in &r.board.conflicts {
        let [a, b] = &conflict.features;
        if r.has_feature(a) && r.has_feature(b) {
            issues.push(
                Issue::new(
                    Severity::Error,
                    "board-conflict",
                    crate::t!(
                        "`{a}` and `{b}` exclude each other on this board: {reason}",
                        a = a,
                        b = b,
                        reason = crate::i18n::tr(&conflict.reason)
                    ),
                )
                .feature(b),
            );
        }
    }
    for (feature, required) in REQUIREMENTS {
        if !r.has_feature(feature) {
            continue;
        }
        for requirement in *required {
            if !r.has_feature(requirement) {
                issues.push(
                    Issue::new(Severity::Error, "requirement", crate::t!("`{feature}` requires `{requirement}`", feature = feature, requirement = requirement))
                        .feature(feature),
                );
            }
        }
    }
}

fn check_overrides(r: &ResolvedSpec, issues: &mut Vec<Issue>) {
    let active: Vec<&str> = r.params().iter().map(|p| p.name.as_str()).collect();
    for name in r.spec.overrides.keys() {
        if r.catalog.param(name).is_none() {
            issues.push(Issue::new(Severity::Error, "unknown-param", crate::t!("unknown parameter `{name}`", name = name)).param(name));
        } else if !active.contains(&name.as_str()) {
            issues.push(
                Issue::new(
                    Severity::Warning,
                    "inactive-param",
                    crate::t!("`{name}` is not compiled in this build: the override has no effect", name = name),
                )
                .param(name),
            );
        }
    }
    if let Err(err) = r.env() {
        let param = match &err {
            SpecError::InvalidValue { name, .. } => Some(name.clone()),
            SpecError::Shape { param, .. } => Some(param.clone()),
            SpecError::UnknownParam(_) => return, // reported above
            _ => None,
        };
        let mut issue = Issue::new(Severity::Error, "invalid-value", err.to_string());
        issue.param = param;
        issues.push(issue);
    }
    // A parameter with a few values: one of them, and its port compiled in
    for param in r.params() {
        let Some(choices) = crate::layout::param_choices(&param.name) else { continue };
        let Some(ParamValue::Scalar(value)) = r.effective_value(param) else { continue };
        match choices.iter().find(|c| c.value == value) {
            None => issues.push(
                Issue::new(
                    Severity::Error,
                    "invalid-choice",
                    crate::t!(
                        "`{name}` = `{value}`: it must be one of {choices}",
                        name = param.name,
                        value = value,
                        choices = choices.iter().map(|c| c.value).collect::<Vec<_>>().join(", ")
                    ),
                )
                .param(&param.name),
            ),
            Some(choice) => {
                if let Some(feature) = choice.feature
                    && !r.has_feature(feature)
                {
                    issues.push(
                        Issue::new(
                            Severity::Error,
                            "choice-feature",
                            crate::t!(
                                "`{name}` sends to {port}, which is not compiled in: enable `{feature}` or choose another port",
                                name = param.name,
                                port = crate::i18n::tr(choice.label),
                                feature = feature
                            ),
                        )
                        .param(&param.name),
                    );
                }
            }
        }
    }
    for param in r.params() {
        let (Some(min), Some(max)) = (param.min, param.max) else { continue };
        let values: Vec<f64> = if param.is_vector() {
            r.vector(&param.name).into_values().collect()
        } else {
            r.scalar(&param.name).into_iter().collect()
        };
        if values.iter().any(|v| *v < min || *v > max) {
            issues.push(
                Issue::new(Severity::Warning, "range", crate::t!("`{name}` is outside the advised range {min}..{max}", name = param.name, min = min, max = max))
                    .param(&param.name),
            );
        }
    }
}

/// The extruders (`NUM_EXTRUDERS`): at most the ones the board drives, and the extra ones take the
/// outputs of other features (the firmware build would stop on them)
fn check_extruders(r: &ResolvedSpec, issues: &mut Vec<Issue>) {
    let extruders = r.extruders();
    if extruders <= 1 {
        return;
    }
    let max = r.board.max_extruders;
    if extruders > max as usize {
        issues.push(
            Issue::new(
                Severity::Error,
                "extruders",
                crate::t!("{n} extruders: this board drives {max} at most", n = extruders, max = max),
            )
            .param("NUM_EXTRUDERS"),
        );
        return;
    }
    for (feature, reason) in &r.board.extruder_conflicts {
        if r.has_feature(feature) {
            issues.push(
                Issue::new(
                    Severity::Error,
                    "extruder-conflict",
                    crate::t!(
                        "`{feature}` and a second extruder exclude each other on this board: {reason}",
                        feature = feature,
                        reason = crate::i18n::tr(reason)
                    ),
                )
                .param("NUM_EXTRUDERS")
                .feature(feature),
            );
        }
    }
}

/// The default volumetric flow limit within what `M200 L` takes: the firmware does not build
/// otherwise (a compile-time check)
fn check_extrusion(r: &ResolvedSpec, issues: &mut Vec<Issue>) {
    if !r.has_feature("with-volumetric-extrusion") {
        return;
    }
    if let (Some(limit), Some(max)) = (r.scalar("DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT"), r.scalar("VOLUMETRIC_EXTRUDER_LIMIT_MAX"))
        && limit > max
    {
        issues.push(
            Issue::new(
                Severity::Error,
                "flow-limit",
                crate::t!(
                    "Volumetric flow limit {limit} mm\u{b3}/s above the highest one M200 L takes ({max} mm\u{b3}/s): raise that maximum, or the firmware does not build",
                    limit = crate::settings::gcode_number(limit),
                    max = crate::settings::gcode_number(max)
                ),
            )
            .param("DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT"),
        );
    }
}

fn check_motion(r: &ResolvedSpec, issues: &mut Vec<Issue>) {
    if !r.has_feature("with-motion") {
        return;
    }
    let clock = r.scalar("STEP_PLANNER_CLOCK_FREQUENCY");
    let sampling = r.scalar("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY");
    // The hardware step engine splits a tick into whole counts of its timers
    if let (Some(engine), Some(clock)) = (r.board.step_engine.filter(|_| r.has_feature("step-engine-dma")), clock)
        && clock > 0.0
        && !(clock.fract() == 0.0 && engine.takes(clock as u64))
    {
        let (below, above) = engine.nearest(clock);
        let nearest = [below, above].into_iter().flatten().map(|hz| hz.to_string()).collect::<Vec<_>>().join(", ");
        issues.push(
            Issue::new(
                Severity::Error,
                "step-engine-clock",
                crate::t!(
                    "Step clock {clock} Hz: the step engine (step-engine-dma) splits a tick into whole counts of its {timer} MHz timers, so it takes {base} Hz divided by a whole number (nearest: {nearest} Hz), or the firmware does not build",
                    clock = clock,
                    timer = engine.timer_hz / 1_000_000,
                    base = engine.base_hz(),
                    nearest = nearest
                ),
            )
            .param("STEP_PLANNER_CLOCK_FREQUENCY"),
        );
    }
    if let (Some(clock), Some(sampling)) = (clock, sampling) {
        if clock <= 0.0 || sampling <= 0.0 {
            issues.push(Issue::new(Severity::Error, "timing", crate::t!("the step clock and the sampling frequency must be positive")));
            return;
        }
        if sampling >= clock {
            issues.push(
                Issue::new(
                    Severity::Error,
                    "timing",
                    crate::t!("the sampling frequency ({sampling} Hz) must be far below the step clock ({clock} Hz)", sampling = sampling, clock = clock),
                )
                .param("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY"),
            );
        }
        if let Some(queue) = r.scalar("U_SEGMENT_QUEUE_SIZE") {
            issues.push(
                Issue::new(
                    Severity::Info,
                    "look-ahead",
                    crate::t!(
                        "{queue} step windows of {window} ms are queued: {ahead} ms of motion ahead of the step ticker",
                        queue = queue,
                        window = format!("{:.1}", 1000.0 / sampling),
                        ahead = format!("{:.0}", 1000.0 * queue / sampling)
                    ),
                )
                .param("U_SEGMENT_QUEUE_SIZE"),
            );
        }
        // What the board keeps up with, all its motors together (0: no cap): above it, the step
        // clock is not the limit
        let max_rate = r.scalar("MAX_STEP_RATE").filter(|rate| *rate > 0.0);
        let units = r.vector("DEFAULT_UNITS_PER_WU");
        let micro_steps = r.vector("DEFAULT_MICRO_STEPS_PER_AXIS");
        let speeds = r.vector("DEFAULT_MAX_SPEED_PS");
        let core_xy = r.has_feature("with-motion-core-xy-kinematics");
        for (axis, units) in &units {
            let Some(micro) = micro_steps.get(axis) else { continue };
            let steps_per_unit = units * micro;
            if steps_per_unit <= 0.0 {
                continue;
            }
            if let Some(speed) = speeds.get(axis) {
                // Core-XY: a diagonal move drives one motor at √2 times the speed
                let factor = if core_xy && (axis == "x" || axis == "y") { std::f64::consts::SQRT_2 } else { 1.0 };
                let rate = speed * steps_per_unit * factor;
                if let Some(max_rate) = max_rate.filter(|max_rate| *max_rate < clock && rate > *max_rate) {
                    issues.push(
                        Issue::new(
                            Severity::Warning,
                            "step-rate",
                            crate::t!(
                                "{axis}: {speed} mm/s{diagonal} needs {rate} steps/s, above the {max_rate} steps/s the board keeps up with (all its motors together, MAX_STEP_RATE): \
                                 the motor tops out at {top} mm/s, whatever the step clock",
                                axis = axis.to_uppercase(),
                                speed = speed,
                                diagonal = if factor > 1.0 { crate::t!(" (Core-XY diagonal)") } else { String::new() },
                                rate = format!("{rate:.0}"),
                                max_rate = max_rate,
                                top = format!("{:.0}", max_rate / (steps_per_unit * factor))
                            ),
                        )
                        .param("MAX_STEP_RATE"),
                    );
                } else if rate > clock {
                    issues.push(
                        Issue::new(
                            Severity::Warning,
                            "step-rate",
                            crate::t!(
                                "{axis}: {speed} mm/s{diagonal} needs {rate} steps/s, above the {clock} Hz step clock (one step per tick): \
                                 the motor tops out at {top} mm/s",
                                axis = axis.to_uppercase(),
                                speed = speed,
                                diagonal = if factor > 1.0 { crate::t!(" (Core-XY diagonal)") } else { String::new() },
                                rate = format!("{rate:.0}"),
                                clock = clock,
                                top = format!("{:.0}", clock / (steps_per_unit * factor))
                            ),
                        )
                        .param("STEP_PLANNER_CLOCK_FREQUENCY"),
                    );
                }
            }
            issues.push(
                Issue::new(
                    Severity::Info,
                    "min-speed",
                    crate::t!(
                        "{axis}: {steps} steps/mm, slowest steady speed {speed} mm/s (2 × sampling frequency / steps per mm)",
                        axis = axis.to_uppercase(),
                        steps = steps_per_unit,
                        speed = format!("{:.2}", 2.0 * sampling / steps_per_unit)
                    ),
                )
                .param("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY"),
            );
        }
    }
}

/// The STM32G0B1 erratum on branches across its two flash banks (ES0548, section 2.2.10)
pub const STM32G0B1_ERRATA_URL: &str =
    "https://www.st.com/resource/en/errata_sheet/es0548-stm32g0b1xbxcxe-device-errata-stmicroelectronics.pdf";

/// On an STM32G0B1 (two flash banks), a firmware whose code goes past the first bank: the prefetch
/// fails on a branch across the banks (erratum ES0548 2.2.10), so the firmware keeps it off (see
/// `board_stm32g0`, `__etext`), a significant loss of performance. Only the code counts: the
/// constant data and the initial values of `.data` after it can take the second bank freely.
///
/// `flash_bytes` is the size of the image and `code_bytes` where its code ends (`.text`), both from
/// the application base; `None` when unknown (a raw binary whose build did not tell it, an estimate
/// without that measurement): then an image past the first bank only gets a note
pub fn flash_bank_issue(board: &crate::catalog::Board, flash_bytes: u64, code_bytes: Option<u64>) -> Option<Issue> {
    if !board.mcu.to_ascii_uppercase().starts_with("STM32G0B1") {
        return None;
    }
    let bank = u64::from(board.memory.flash_size / 2);
    let past = |bytes: u64| (u64::from(board.memory.app_offset) + bytes).checked_sub(bank).filter(|over| *over > 0);
    let mut issue = match code_bytes {
        Some(code) => Issue::new(
            Severity::Warning,
            "flash-bank",
            crate::t!(
                "The code of the firmware ends {over} KB past the first flash bank of the {mcu} ({bank} KB): the \
                 firmware then keeps the flash prefetch off, since it fails when branching across the flash banks \
                 (erratum ES0548, section 2.2.10 \u{201c}Prefetch failure when branching across flash memory \
                 banks\u{201d}), and loses a significant part of its performance. Make the code smaller: fewer \
                 features, or the size-optimized cargo profile. Only the code counts: the constant data can take \
                 the second bank.",
                over = past(code)?.div_ceil(1024),
                mcu = board.mcu,
                bank = bank / 1024
            ),
        ),
        None => Issue::new(
            Severity::Info,
            "flash-bank",
            crate::t!(
                "The image ends {over} KB past the first flash bank of the {mcu} ({bank} KB), and where its code \
                 ends is not known. Only the code counts: when it reaches the second bank the firmware keeps the \
                 flash prefetch off, since it fails when branching across the flash banks (erratum ES0548, \
                 section 2.2.10), and loses a significant part of its performance; constant data there costs \
                 nothing. The firmware tells it at boot: \u{201c}Flash prefetch on\u{201d} or \u{201c}Flash \
                 prefetch off\u{201d}.",
                over = past(flash_bytes)?.div_ceil(1024),
                mcu = board.mcu,
                bank = bank / 1024
            ),
        ),
    };
    issue.url = Some(STM32G0B1_ERRATA_URL.to_string());
    Some(issue)
}

/// Checks the size of a firmware image against the room the board leaves for it
pub fn check_image_size(board: &crate::catalog::Board, image_len: usize) -> Issue {
    let capacity = board.memory.app_capacity() as usize;
    let percent = 100.0 * image_len as f64 / capacity as f64;
    if image_len > capacity {
        Issue::new(
            Severity::Error,
            "image-size",
            crate::t!("The image ({size} bytes) does not fit in the {capacity} bytes of flash left for it", size = image_len, capacity = capacity),
        )
    } else {
        Issue::new(
            Severity::Info,
            "image-size",
            crate::t!("The image takes {size} of {capacity} bytes of flash ({percent}%)", size = image_len, capacity = capacity, percent = format!("{percent:.1}")),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::catalog::ParamValue;
    use crate::spec::tests::catalog;

    fn codes(issues: &[Issue], severity: Severity) -> Vec<String> {
        issues.iter().filter(|i| i.severity == severity).map(|i| i.code.clone()).collect()
    }

    #[test]
    fn a_profile_as_is_has_no_errors() {
        let issues = validate(&catalog(), &BuildSpec::new("test", "test_board_fdm"));
        assert!(!has_errors(&issues), "{issues:?}");
        // Look-ahead plus one minimum speed per axis
        assert!(codes(&issues, Severity::Info).contains(&"look-ahead".to_string()));
        let look_ahead = issues.iter().find(|i| i.code == "look-ahead").unwrap();
        assert!(look_ahead.message.contains("128 ms"), "{}", look_ahead.message);
        let min_x = issues.iter().find(|i| i.code == "min-speed" && i.message.starts_with("X")).unwrap();
        assert!(min_x.message.contains("80 steps/mm") && min_x.message.contains("3.12 mm/s"), "{}", min_x.message);
    }

    #[test]
    fn conflicting_and_missing_features_are_errors() {
        let catalog = catalog();
        let mut spec = BuildSpec::new("test", "test_board");
        spec.extra_features = vec!["float-point-f64-impl".into(), "with-pressure-advance".into(), "nope".into()];
        let issues = validate(&catalog, &spec);
        let errors = codes(&issues, Severity::Error);
        assert_eq!(errors.first().map(String::as_str), Some("resolve"), "{issues:?}");

        spec.extra_features = vec!["float-point-f64-impl".into(), "with-pressure-advance".into()];
        let errors = codes(&validate(&catalog, &spec), Severity::Error);
        assert!(errors.contains(&"conflict".to_string()), "{errors:?}");
        assert!(errors.contains(&"requirement".to_string()), "{errors:?}");
    }

    #[test]
    fn step_rate_above_the_clock_is_a_warning() {
        let catalog = catalog();
        let mut spec = BuildSpec::new("test", "test_board");
        // 500 mm/s × 80 steps/mm = 40 kHz: at the limit, no warning
        assert!(!codes(&validate(&catalog, &spec), Severity::Warning).contains(&"step-rate".to_string()));
        spec.overrides.insert("STEP_PLANNER_CLOCK_FREQUENCY".into(), ParamValue::Scalar("30000".into()));
        let issues = validate(&catalog, &spec);
        let warning = issues.iter().find(|i| i.code == "step-rate").expect("a step rate warning");
        assert!(warning.message.contains("tops out at 375 mm/s"), "{}", warning.message);
    }

    #[test]
    fn sampling_at_or_above_the_clock_is_an_error() {
        let catalog = catalog();
        let mut spec = BuildSpec::new("test", "test_board");
        spec.overrides.insert("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY".into(), ParamValue::Scalar("40000".into()));
        assert!(codes(&validate(&catalog, &spec), Severity::Error).contains(&"timing".to_string()));
    }

    /// `NUM_EXTRUDERS`: at most the board's, and the second extruder takes the chamber's outputs
    /// on the MKS Robin Nano V3.1
    #[test]
    fn extruders_of_the_board() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../catalog/catalog.json");
        let catalog = Catalog::from_json(&std::fs::read_to_string(path).expect("catalog.json")).expect("a valid catalog");
        let mut spec = BuildSpec::new("mks_robin_nano_v3_1", "mks_robin_nano_fdm");
        let errors = |spec: &BuildSpec| codes(&validate(&catalog, spec), Severity::Error);
        assert!(errors(&spec).is_empty(), "{:?}", errors(&spec));
        spec.overrides.insert("NUM_EXTRUDERS".into(), ParamValue::Scalar("2".into()));
        assert!(errors(&spec).is_empty(), "{:?}", errors(&spec));
        spec.extra_features = vec!["with-chamber".into()];
        assert_eq!(errors(&spec), ["extruder-conflict"]);
        spec.extra_features.clear();
        spec.overrides.insert("NUM_EXTRUDERS".into(), ParamValue::Scalar("3".into()));
        assert_eq!(errors(&spec), ["extruders"]);
    }

    /// The step engine of the SKR Mini E3 splits a tick into 64 counts of its 64 MHz timers: the
    /// step clock is 1 MHz divided by a whole number. And its MAX_STEP_RATE, not the step clock,
    /// limits a fast extruder
    #[test]
    fn step_engine_clock_and_max_step_rate() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../catalog/catalog.json");
        let catalog = Catalog::from_json(&std::fs::read_to_string(path).expect("catalog.json")).expect("a valid catalog");
        let engine = catalog.board("skr_mini_e3_v3").and_then(|b| b.step_engine).expect("the step engine of the SKR");
        assert!(engine.takes(40_000) && engine.takes(50_000) && engine.takes(62_500) && engine.takes(100_000));
        assert!(!engine.takes(80_000) && !engine.takes(0));
        assert_eq!(engine.nearest(80_000.0), (Some(62_500), Some(100_000)));
        assert_eq!(engine.nearest(50_000.0), (Some(50_000), Some(50_000)));

        let mut spec = BuildSpec::new("skr_mini_e3_v3", "skr_mini_e3_v3");
        // The motion of the profile (none of its fine-grained features is on in a bare spec)
        spec.extra_features = ["with-motion", "with-motion-stepper", "with-x-axis", "with-y-axis", "with-z-axis", "with-e-axis", "with-trinamic"]
            .into_iter()
            .map(String::from)
            .collect();
        let issues = |spec: &BuildSpec| validate(&catalog, spec);
        let clock_error = |spec: &BuildSpec| issues(spec).into_iter().find(|i| i.code == "step-engine-clock");
        spec.overrides.insert("STEP_PLANNER_CLOCK_FREQUENCY".into(), ParamValue::Scalar("80000".into()));
        // Without the step engine, any step clock
        assert!(clock_error(&spec).is_none());
        spec.extra_features.push("step-engine-dma".into());
        let error = clock_error(&spec).expect("80 kHz refused by the step engine");
        assert_eq!(error.severity, Severity::Error);
        assert!(error.message.contains("62500, 100000"), "{}", error.message);
        spec.overrides.insert("STEP_PLANNER_CLOCK_FREQUENCY".into(), ParamValue::Scalar("100000".into()));
        assert!(clock_error(&spec).is_none());

        // An extruder at 800 steps/mm and 120 mm/s: 96000 steps/s, above the board's MAX_STEP_RATE
        // (below the 100 kHz step clock)
        let e = |value: &str| ParamValue::Vector([("e".to_string(), value.to_string())].into());
        spec.overrides.insert("DEFAULT_UNITS_PER_WU".into(), e("50"));
        spec.overrides.insert("DEFAULT_MICRO_STEPS_PER_AXIS".into(), e("16"));
        spec.overrides.insert("DEFAULT_MAX_SPEED_PS".into(), e("120"));
        spec.overrides.insert("MAX_STEP_RATE".into(), ParamValue::Scalar("28000".into()));
        // The sampling frequency (not computed from the defaults on this board)
        spec.overrides.insert("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY".into(), ParamValue::Scalar("125".into()));
        let warnings: Vec<Issue> = issues(&spec).into_iter().filter(|i| i.code == "step-rate").collect();
        assert!(
            warnings.iter().any(|w| w.message.starts_with("E:") && w.message.contains("MAX_STEP_RATE") && w.message.contains("tops out at 35 mm/s")),
            "{warnings:?}"
        );
        assert!(!warnings.iter().any(|w| w.message.starts_with("E:") && w.message.contains("step clock (one step per tick)")), "{warnings:?}");
    }

    #[test]
    fn override_problems() {
        let catalog = catalog();
        let mut spec = BuildSpec::new("test", "test_board");
        spec.overrides.insert("NOPE".into(), ParamValue::Scalar("1".into()));
        spec.overrides.insert("STEP_PLANNER_CLOCK_FREQUENCY".into(), ParamValue::Scalar("x".into()));
        let issues = validate(&catalog, &spec);
        let errors = codes(&issues, Severity::Error);
        assert!(errors.contains(&"unknown-param".to_string()), "{issues:?}");
    }

    #[test]
    fn image_size() {
        let catalog = catalog();
        let board = &catalog.boards[0];
        assert_eq!(check_image_size(board, 100_000).severity, Severity::Info);
        assert_eq!(check_image_size(board, 600_000).severity, Severity::Error);
    }
}
