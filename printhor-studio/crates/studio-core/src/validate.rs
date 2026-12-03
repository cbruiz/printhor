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
    check_overrides(&resolved, &mut issues);
    check_motion(&resolved, &mut issues);
    issues.sort_by_key(|i| i.severity);
    issues
}

pub fn has_errors(issues: &[Issue]) -> bool {
    issues.iter().any(|i| i.severity == Severity::Error)
}

fn check_features(r: &ResolvedSpec, issues: &mut Vec<Issue>) {
    for feature in &r.spec.extra_features {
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
    // 64-bit float and 128-bit fixed point: emulated in software on a microcontroller
    if let Some(precision) = r.precision()
        && precision != crate::machine::Precision::F32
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

fn check_motion(r: &ResolvedSpec, issues: &mut Vec<Issue>) {
    if !r.has_feature("with-motion") {
        return;
    }
    let clock = r.scalar("STEP_PLANNER_CLOCK_FREQUENCY");
    let sampling = r.scalar("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY");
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
                if rate > clock {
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

/// On an STM32G0B1 (two flash banks), a firmware that goes past the first bank: the prefetch fails
/// on every branch across the banks (erratum ES0548 2.2.10), a significant loss of performance.
/// `flash_bytes` is the size of the image written at the application offset
pub fn flash_bank_issue(board: &crate::catalog::Board, flash_bytes: u64) -> Option<Issue> {
    if !board.mcu.to_ascii_uppercase().starts_with("STM32G0B1") {
        return None;
    }
    let bank = u64::from(board.memory.flash_size / 2);
    let end = u64::from(board.memory.app_offset) + flash_bytes;
    if end <= bank {
        return None;
    }
    let mut issue = Issue::new(
        Severity::Warning,
        "flash-bank",
        crate::t!(
            "The firmware ends {over} KB past the first flash bank of the {mcu} ({bank} KB): code running \
             across both banks loses a significant part of its performance, since the prefetch fails when \
             branching across the flash banks (erratum ES0548, section 2.2.10 \u{201c}Prefetch failure when \
             branching across flash memory banks\u{201d}). Make the firmware smaller: fewer features, or the \
             size-optimized cargo profile.",
            over = (end - bank).div_ceil(1024),
            mcu = board.mcu,
            bank = bank / 1024
        ),
    );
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
