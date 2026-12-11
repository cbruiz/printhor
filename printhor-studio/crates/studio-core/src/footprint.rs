//! Firmware footprint: the flash and the static RAM of printhor builds, **measured** by building
//! the checkout (`studio-footprint`), and the **estimate** of a configuration from those
//! measurements.
//!
//! The measurements (`catalog/footprint.json`) are plain builds: a profile, some extra features,
//! some parameter overrides, and the size of the ELF (or why the build failed). For every profile
//! [plan] lists: the profile alone, the profile plus each feature that can be added, the
//! combinations of each purpose and kinematics, and each parameter that sizes a buffer or a queue
//! at a second value.
//!
//! An estimate starts from the measured build closest to the configuration (same profile, the
//! largest subset of its extra features, no overrides) and adds the measured cost of each remaining
//! feature (on the same profile, else the same board, else the same target) and of each override
//! of a sizing parameter (its cost per unit times the change). Features interact, so it is an
//! estimate; a measured build of the exact configuration gives the exact figure.

use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

use crate::catalog::{Catalog, FIRMWARE_CRATE, FeatureGroup, ParamKind, ParamValue, SourceInfo};
use crate::features;
use crate::machine::{self, Kinematics, Purpose};
use crate::spec::{BuildSpec, ResolvedSpec, parse_number};
use crate::validate::{Issue, REQUIREMENTS, Severity};

/// The size of a build: bytes of flash (the image) and of static RAM (data + bss)
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq, Eq)]
pub struct Size {
    pub flash: u32,
    pub ram: u32,
    /// Bytes from the application base to the end of the code (see
    /// [crate::image::SizeReport::code_bytes]): `None` in the measurements made before it was
    /// recorded
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub code: Option<u32>,
}

/// The difference of two sizes of code, when both are known
fn code_diff(size: Option<u32>, base: Option<u32>) -> Option<i64> {
    Some(i64::from(size?) - i64::from(base?))
}

/// One measured build
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Measurement {
    pub profile: String,
    /// Extra features on top of the profile, sorted
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub features: Vec<String>,
    /// Scalar parameter overrides
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub overrides: BTreeMap<String, String>,
    /// The default of each overridden parameter in that build (the cost per unit is relative to it)
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub defaults: BTreeMap<String, String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub size: Option<Size>,
    /// The first error of a failed build
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

impl Measurement {
    /// What identifies the build (to resume a campaign)
    pub fn key(&self) -> String {
        let overrides: Vec<String> = self.overrides.iter().map(|(k, v)| format!("{k}={v}")).collect();
        format!("{}|{}|{}", self.profile, self.features.join(","), overrides.join(","))
    }

    pub fn new(profile: &str, features: &[String]) -> Measurement {
        let mut features = features.to_vec();
        features.sort();
        features.dedup();
        Measurement {
            profile: profile.to_string(),
            features,
            overrides: BTreeMap::new(),
            defaults: BTreeMap::new(),
            size: None,
            error: None,
        }
    }

    /// The build specification of this measurement
    pub fn spec(&self, catalog: &Catalog) -> Option<BuildSpec> {
        let board = catalog.board_of_profile(&self.profile)?;
        let mut spec = BuildSpec::new(&board.id, &self.profile);
        spec.extra_features = self.features.clone();
        spec.overrides = self.overrides.iter().map(|(k, v)| (k.clone(), ParamValue::Scalar(v.clone()))).collect();
        Some(spec)
    }
}

/// The measurements of a checkout
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct Footprint {
    /// The checkout measured
    pub source: SourceInfo,
    /// The cargo profile of the builds (`release-opt`)
    pub cargo_profile: String,
    /// A fingerprint of the sources measured (the revision and the uncommitted changes): the
    /// measurements of other sources are not mixed with these (see `studio-footprint`)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tree: Option<String>,
    pub measurements: Vec<Measurement>,
}

impl Footprint {
    pub fn from_json(json: &str) -> Result<Self, serde_json::Error> {
        serde_json::from_str(json)
    }

    /// JSON with one measurement per line (small, and readable in a diff)
    pub fn to_json(&self) -> String {
        let mut out = String::from("{\n");
        out.push_str(&format!("\"source\": {},\n", serde_json::to_string(&self.source).expect("serializes")));
        out.push_str(&format!("\"cargo_profile\": {},\n", serde_json::to_string(&self.cargo_profile).expect("serializes")));
        if let Some(tree) = &self.tree {
            out.push_str(&format!("\"tree\": {},\n", serde_json::to_string(tree).expect("serializes")));
        }
        out.push_str("\"measurements\": [\n");
        let lines: Vec<String> =
            self.measurements.iter().map(|m| serde_json::to_string(m).expect("serializes")).collect();
        out.push_str(&lines.join(",\n"));
        out.push_str("\n]\n}\n");
        out
    }

    fn find(&self, profile: &str, features: &[&str], overrides: &BTreeMap<String, String>) -> Option<&Measurement> {
        self.measurements.iter().find(|m| {
            m.profile == profile
                && m.features.len() == features.len()
                && features.iter().all(|f| m.features.iter().any(|g| g == f))
                && &m.overrides == overrides
        })
    }

    fn base(&self, profile: &str) -> Option<Size> {
        self.find(profile, &[], &BTreeMap::new()).and_then(|m| m.size)
    }

    /// Whether anything was measured for a profile
    pub fn has_profile(&self, profile: &str) -> bool {
        self.base(profile).is_some()
    }

    /// The measured size of a profile alone
    pub fn profile_size(&self, profile: &str) -> Option<Size> {
        self.base(profile)
    }

    /// The features of the motion stack a profile lacks ([machine::STEPPER_MOTION]): measured
    /// together, as the studio always sets them
    fn missing_stack(catalog: &Catalog, profile: &str) -> Vec<String> {
        let Some(board) = catalog.board_of_profile(profile) else { return vec![] };
        let locked = board.profile(profile).and_then(|p| features::resolve(&catalog.crates, FIRMWARE_CRATE, &p.features).ok());
        let mut out: Vec<String> = machine::STEPPER_MOTION
            .iter()
            .filter(|f| !locked.as_ref().is_some_and(|l| l.has(FIRMWARE_CRATE, f)))
            .map(|f| f.to_string())
            .collect();
        out.sort();
        out
    }

    /// The cost of a feature of the motion stack: the whole stack the profile lacks, measured
    /// together, counted once (on its first feature; the others cost nothing on their own)
    fn stack_cost(&self, catalog: &Catalog, profile: &str, feature: &str) -> Option<Cost> {
        for (rank, p) in related_profiles(catalog, profile).iter().enumerate() {
            let missing = Self::missing_stack(catalog, p);
            if !missing.iter().any(|f| f == feature) {
                continue;
            }
            let with: Vec<String> = missing.iter().filter(|f| *f != feature).cloned().collect();
            let names: Vec<&str> = missing.iter().map(String::as_str).collect();
            let Some(m) = self.find(p, &names, &BTreeMap::new()) else { continue };
            if let Some(error) = &m.error {
                if rank == 0 {
                    return Some(Cost { flash: 0, ram: 0, code: None, approximate: false, error: Some(error.clone()), measured_on: p.clone(), with });
                }
                continue;
            }
            let (Some(size), Some(base)) = (m.size, self.base(p)) else { continue };
            let first = missing.first().is_some_and(|f| f == feature);
            return Some(Cost {
                flash: if first { size.flash as i64 - base.flash as i64 } else { 0 },
                ram: if first { size.ram as i64 - base.ram as i64 } else { 0 },
                code: if first { code_diff(size.code, base.code) } else { Some(0) },
                approximate: rank > 0,
                error: None,
                measured_on: p.clone(),
                with,
            });
        }
        None
    }

    /// The cost of adding a feature to a profile, measured on it (`approximate: false`) or on a
    /// related profile: same board, then same target
    pub fn feature_cost(&self, catalog: &Catalog, profile: &str, feature: &str) -> Option<Cost> {
        if machine::STEPPER_MOTION.contains(&feature) {
            return self.stack_cost(catalog, profile, feature);
        }
        let cost = self.measured_cost(catalog, profile, feature);
        // The extra axes cost the same: only one is measured (see [plan])
        match cost {
            None if EXTRA_AXES.contains(&feature) && feature != EXTRA_AXES[0] => {
                self.measured_cost(catalog, profile, EXTRA_AXES[0]).map(|c| Cost { approximate: true, ..c })
            }
            cost => cost,
        }
    }

    fn measured_cost(&self, catalog: &Catalog, profile: &str, feature: &str) -> Option<Cost> {
        let candidates = related_profiles(catalog, profile);
        for (rank, p) in candidates.iter().enumerate() {
            let required = needs(catalog, p, feature);
            let required: Vec<&str> = required.iter().map(String::as_str).collect();
            let mut with: Vec<&str> = required.clone();
            with.push(feature);
            let Some(m) = self.find(p, &with, &BTreeMap::new()) else { continue };
            if let Some(error) = &m.error {
                // A failure elsewhere says little about this profile
                if rank == 0 {
                    let with = required.iter().map(|f| f.to_string()).collect();
                    return Some(Cost { flash: 0, ram: 0, code: None, approximate: false, error: Some(error.clone()), measured_on: p.clone(), with });
                }
                continue;
            }
            let base = if required.is_empty() {
                self.base(p)
            } else {
                self.find(p, &required, &BTreeMap::new()).and_then(|m| m.size)
            };
            let (Some(size), Some(base)) = (m.size, base) else { continue };
            return Some(Cost {
                flash: size.flash as i64 - base.flash as i64,
                ram: size.ram as i64 - base.ram as i64,
                code: code_diff(size.code, base.code),
                approximate: rank > 0,
                error: None,
                measured_on: p.clone(),
                with: required.iter().map(|f| f.to_string()).collect(),
            });
        }
        None
    }

    /// The cost per unit of a sizing parameter on a profile (or a related one): bytes of flash and
    /// of RAM per unit of the value
    pub fn param_slope(&self, catalog: &Catalog, profile: &str, param: &str) -> Option<Slope> {
        for (rank, p) in related_profiles(catalog, profile).iter().enumerate() {
            // Measured with the motion stack (see [plan]): against the same build without the override
            let Some(m) = self.measurements.iter().find(|m| &m.profile == p && m.overrides.len() == 1 && m.overrides.contains_key(param)) else {
                continue;
            };
            let names: Vec<&str> = m.features.iter().map(String::as_str).collect();
            let Some(base) = self.find(p, &names, &BTreeMap::new()).and_then(|b| b.size) else { continue };
            let (Some(size), Some(value), Some(default)) = (
                m.size,
                m.overrides.get(param).and_then(|v| parse_number(v)),
                m.defaults.get(param).and_then(|v| parse_number(v)),
            ) else {
                continue;
            };
            if value == default {
                continue;
            }
            let units = value - default;
            return Some(Slope {
                flash: (size.flash as f64 - base.flash as f64) / units,
                ram: (size.ram as f64 - base.ram as f64) / units,
                code: code_diff(size.code, base.code).map(|code| code as f64 / units),
                approximate: rank > 0,
            });
        }
        None
    }
}

/// What a feature needs on top of a profile to build: its cost is measured with them, against them
/// alone. Besides the requirements of printhor ([REQUIREMENTS], e.g. pressure advance: the E axis):
/// - on a profile without the stepper motion (the bare board profiles: a purpose adds it), the
///   motion stack every machine has ([machine::STEPPER_MOTION]). Measured alone on the bare board,
///   most features do not build (the arcs, the homing, the EEPROM... without motion), while every
///   configuration of the studio has it;
/// - the SD card with its bus (`with-spi` + `sd-card-uses-spi`, or SDIO) and the bus with the card:
///   they only build together, as the studio sets them.
///
/// And the features it enables itself (`with-print-job`: the SD card; `with-probe`: the homing and
/// the endstops): its cost is then what it adds on its own, and an estimate that has them too does
/// not count them twice
fn needs(catalog: &Catalog, profile: &str, feature: &str) -> Vec<String> {
    let Some(board) = catalog.board_of_profile(profile) else { return vec![] };
    let profile_features = board.profile(profile).map(|p| p.features.clone()).unwrap_or_default();
    let locked = features::resolve(&catalog.crates, FIRMWARE_CRATE, &profile_features).ok();
    let mut required: Vec<&str> = REQUIREMENTS.iter().find(|(f, _)| *f == feature).map(|(_, r)| r.to_vec()).unwrap_or_default();
    let enabled = enabled_features(catalog, &profile_features, &[feature.to_string()]);
    required.extend(enabled.iter().map(String::as_str));
    // The motion stack only builds as a whole (no motion without an axis, no axis without the
    // motion): a feature of it needs the rest of it
    required.extend(machine::STEPPER_MOTION);
    let bus = board.sd_card_bus.features();
    if matches!(feature, "with-sd-card" | "with-print-job") {
        required.extend(bus);
    }
    if feature.starts_with("sd-card-uses-") {
        required.push("with-sd-card");
        required.extend(bus.iter().filter(|f| **f != feature));
    }
    let mut out: Vec<String> = required
        .into_iter()
        .filter(|r| *r != feature && !locked.as_ref().is_some_and(|l| l.has(FIRMWARE_CRATE, r)))
        .map(str::to_string)
        .collect();
    out.sort();
    out.dedup();
    out
}

/// Whether the cost of a feature is measured (see [plan]): the motion stack as a whole, and the
/// features of the measured groups
fn measurable(catalog: &Catalog, feature: &str) -> bool {
    machine::STEPPER_MOTION.contains(&feature)
        || catalog.feature(feature).is_some_and(|f| measured_group(f.group) || f.name == "anthropomorphic-quad-robot")
}

/// The measurable features a build ends up with beyond its profile: the ones it names and the ones
/// they enable (`with-print-job` the SD card, `with-probe` the homing and the endstops), sorted. The
/// Cartesian kinematics (printhor's default) is left out: explicit or not, the same build. What the
/// measured builds and a configuration are compared by
fn enabled_features(catalog: &Catalog, profile_features: &[String], features: &[String]) -> Vec<String> {
    let cartesian = Kinematics::Cartesian.feature();
    let mut all = profile_features.to_vec();
    all.extend(features.iter().cloned());
    let (Ok(locked), Ok(resolved)) = (
        features::resolve(&catalog.crates, FIRMWARE_CRATE, profile_features),
        features::resolve(&catalog.crates, FIRMWARE_CRATE, &all),
    ) else {
        // Unknown to this catalog: the features as named
        let mut out: Vec<String> = features.iter().filter(|f| Some(f.as_str()) != cartesian).cloned().collect();
        out.sort();
        out.dedup();
        return out;
    };
    let mut out: Vec<String> = catalog
        .features
        .iter()
        .map(|f| f.name.as_str())
        .filter(|f| resolved.has(FIRMWARE_CRATE, f) && !locked.has(FIRMWARE_CRATE, f))
        .filter(|f| Some(*f) != cartesian && measurable(catalog, f))
        .map(str::to_string)
        .collect();
    // Named but not in the catalog of features (still told apart)
    out.extend(features.iter().filter(|f| catalog.feature(f).is_none() && !machine::STEPPER_MOTION.contains(&f.as_str())).cloned());
    out.sort();
    out.dedup();
    out
}

/// The profile itself, the other profiles of its board, then the profiles of the boards with the
/// same target
fn related_profiles(catalog: &Catalog, profile: &str) -> Vec<String> {
    let mut out = vec![profile.to_string()];
    let Some(board) = catalog.board_of_profile(profile) else { return out };
    out.extend(board.profiles.iter().filter(|p| p.id != profile).map(|p| p.id.clone()));
    for other in catalog.boards.iter().filter(|b| b.id != board.id && b.target == board.target) {
        out.extend(other.profiles.iter().map(|p| p.id.clone()));
    }
    out
}

/// The measured cost of adding a feature
#[derive(Clone, Debug, PartialEq)]
pub struct Cost {
    pub flash: i64,
    pub ram: i64,
    /// Of the code ([Size::code]), when both builds tell it
    pub code: Option<i64>,
    /// Measured on another profile (`measured_on`)
    pub approximate: bool,
    /// The build failed on this profile
    pub error: Option<String>,
    pub measured_on: String,
    /// What the feature was measured with (`needs`: the motion stack of a bare profile, the bus of
    /// the SD card...). A failure says a configuration with the feature fails only when it has these
    /// too: without them it is another build
    pub with: Vec<String>,
}

impl Cost {
    /// Whether the failure of the measured build applies to a configuration with these features
    /// beyond its profile (the feature itself, or not yet): it has everything that build had
    pub fn failure_applies(&self, requested: &[String]) -> bool {
        self.error.is_some() && self.with.iter().all(|f| requested.contains(f))
    }
}

/// Bytes per unit of a parameter
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slope {
    pub flash: f64,
    pub ram: f64,
    pub code: Option<f64>,
    pub approximate: bool,
}

/// What contributes to an estimate
#[derive(Clone, Debug, PartialEq)]
pub enum PartKind {
    /// The measured build the estimate starts from
    Base,
    Feature,
    Param,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Part {
    pub kind: PartKind,
    /// The feature or parameter (the base: its features, comma separated)
    pub name: String,
    pub flash: i64,
    pub ram: i64,
    /// Of the code ([Size::code]), when the measurements tell it
    pub code: Option<i64>,
    pub approximate: bool,
    /// A short explanation (e.g. `48 × 192 B`)
    pub detail: String,
}

/// The estimated footprint of a configuration
#[derive(Clone, Debug, PartialEq)]
pub struct Estimate {
    pub flash: u64,
    pub ram: u64,
    /// Bytes from the application base to the end of the code ([Size::code]), when every
    /// measurement it adds up tells it
    pub code: Option<u64>,
    pub flash_capacity: u32,
    pub ram_capacity: u32,
    /// A measured build matched the configuration
    pub exact: bool,
    /// Some part was measured on another profile
    pub approximate: bool,
    pub parts: Vec<Part>,
    /// Requested features with no measurement
    pub unknown: Vec<String>,
    /// The requested features (or the combination of them) whose build failed when measured: only
    /// when the measured build is this configuration (the same features on this profile). A smaller
    /// measured build that failed tells nothing about this one: the features it adds may be what that
    /// build lacked (a feature measured alone on a bare profile, without the motion it needs). Then
    /// the feature has no cost estimate ([Self::unknown]). (feature, error)
    pub failing: Vec<(String, String)>,
    /// The features of the configuration beyond its profile (what the measured builds are told
    /// apart by)
    pub requested: Vec<String>,
}

impl Estimate {
    /// Whether the failure of a measured build (`cost`) says this configuration fails with the
    /// feature (see [Cost::failure_applies])
    pub fn failure_applies(&self, cost: &Cost) -> bool {
        cost.failure_applies(&self.requested)
    }

    pub fn flash_ratio(&self) -> f64 {
        self.flash as f64 / self.flash_capacity.max(1) as f64
    }

    pub fn ram_ratio(&self) -> f64 {
        self.ram as f64 / self.ram_capacity.max(1) as f64
    }

    /// RAM left for the stacks
    pub fn ram_free(&self) -> i64 {
        self.ram_capacity as i64 - self.ram as i64
    }

    /// A real build as an estimate (exact, nothing estimated): for [real_issues]
    pub fn built(flash: u64, ram: u64, flash_capacity: u32, ram_capacity: u32) -> Estimate {
        Estimate {
            flash,
            ram,
            code: None,
            flash_capacity,
            ram_capacity,
            exact: true,
            approximate: false,
            parts: Vec::new(),
            unknown: Vec::new(),
            failing: Vec::new(),
            requested: Vec::new(),
        }
    }
}

/// Flash use above which a warning is shown
pub const FLASH_WARN: f64 = 0.9;
/// RAM use above which a warning is shown (the rest is the stack)
pub const RAM_WARN: f64 = 0.85;
/// RAM left for the stacks below which a warning is shown, whatever the ratio
pub const MIN_FREE_RAM: i64 = 8 * 1024;
/// A parameter change costing more RAM than this gets a note in its panel
pub const PARAM_NOTE_RAM: i64 = 1024;

/// The estimate of a configuration, `None` without measurements of its profile
pub fn estimate(footprint: &Footprint, r: &ResolvedSpec) -> Option<Estimate> {
    let profile_features = features::resolve(&r.catalog.crates, FIRMWARE_CRATE, &r.profile.features).ok()?;
    // The profile measured: this one, else the one of the board the measurements are made on (see
    // [plan]), its features then counted as features of the configuration
    let measured = if footprint.has_profile(&r.profile.id) {
        r.profile
    } else {
        r.board.profiles.iter().find(|p| footprint.has_profile(&p.id))?
    };
    let profile = measured.id.as_str();
    let mut named: Vec<String> = r
        .spec
        .extra_features
        .iter()
        .chain(r.requested.iter().filter(|f| !r.is_chosen(f) && !r.board.board_features.contains(f)))
        .filter(|f| !profile_features.has(FIRMWARE_CRATE, f))
        .cloned()
        .collect();
    if measured.id != r.profile.id {
        named.extend(r.profile.features.iter().cloned());
    }
    // With what they enable: the measured builds are compared by it
    let requested = enabled_features(r.catalog, &measured.features, &named);
    let base = nearest_build(footprint, r.catalog, profile, &requested)?;
    let size = base.measurement.size?;
    let base_features = &base.measurement.features;
    let mut parts = vec![Part {
        kind: PartKind::Base,
        name: base_features.join(", "),
        flash: size.flash as i64,
        ram: size.ram as i64,
        code: size.code.map(i64::from),
        approximate: false,
        detail: if base_features.is_empty() {
            crate::t!("{profile} (measured)", profile = crate::i18n::tr(&measured.label))
        } else {
            crate::t!("{profile} + {features} (measured)", profile = crate::i18n::tr(&measured.label), features = base_features.join(", "))
        },
    }];
    let mut unknown = Vec::new();
    let mut failing = Vec::new();
    // What the measured build has and the configuration has not: its measured cost taken away
    for (feature, cost) in &base.surplus {
        parts.push(Part {
            kind: PartKind::Feature,
            name: format!("\u{2212}{feature}"),
            flash: -cost.flash,
            ram: -cost.ram,
            code: cost.code.map(|code| -code),
            approximate: true,
            detail: crate::t!("in the measured build, not in this configuration"),
        });
    }
    for feature in requested.iter().filter(|f| !base.enabled.contains(f) && !NEGLIGIBLE.contains(&f.as_str())) {
        match footprint.feature_cost(r.catalog, profile, feature) {
            // The checks report a feature the board does not build (`broken_features`): not again
            Some(Cost { error: Some(_), .. }) if r.board.broken_features.contains_key(feature) => {}
            // The configuration has everything the failed build had: adding more does not make an
            // incompatibility build
            Some(cost @ Cost { error: Some(_), .. }) if cost.measured_on == profile && cost.failure_applies(&requested) => {
                failing.push((feature.clone(), cost.error.unwrap_or_default()))
            }
            // A build lacking what the feature needs failed: no cost known for this combination
            Some(Cost { error: Some(_), .. }) => unknown.push(feature.clone()),
            Some(cost) => parts.push(Part {
                kind: PartKind::Feature,
                name: feature.clone(),
                flash: cost.flash,
                ram: cost.ram,
                code: cost.code,
                approximate: cost.approximate,
                detail: if cost.approximate { crate::t!("measured on {profile}", profile = cost.measured_on) } else { String::new() },
            }),
            None => unknown.push(feature.clone()),
        }
    }
    // Features of the profile switched off: their measured cost (on another profile) taken away
    for feature in r.spec.removed_features.iter().filter(|f| profile_features.has(FIRMWARE_CRATE, f) && !r.has_feature(f)) {
        match footprint.feature_cost(r.catalog, profile, feature) {
            Some(Cost { error: None, flash, ram, code, measured_on, .. }) => parts.push(Part {
                kind: PartKind::Feature,
                name: format!("\u{2212}{feature}"),
                flash: -flash,
                ram: -ram,
                code: code.map(|code| -code),
                approximate: true,
                detail: crate::t!("switched off (measured on {profile})", profile = measured_on),
            }),
            _ => unknown.push(format!("\u{2212}{feature}")),
        }
    }
    for (name, value) in &r.spec.overrides {
        let (Some(param), ParamValue::Scalar(text)) = (r.catalog.param(name), value) else { continue };
        if !param.footprint || !matches!(param.kind, ParamKind::Scalar { .. }) {
            continue;
        }
        let (Some(value), Some(ParamValue::Scalar(default))) = (parse_number(text), r.default_value(param)) else {
            continue;
        };
        let Some(default) = parse_number(&default) else { continue };
        let Some(slope) = footprint.param_slope(r.catalog, profile, name) else { continue };
        let units = value - default;
        parts.push(Part {
            kind: PartKind::Param,
            name: name.clone(),
            flash: (slope.flash * units).round() as i64,
            ram: (slope.ram * units).round() as i64,
            code: slope.code.map(|code| (code * units).round() as i64),
            approximate: slope.approximate,
            detail: format!("{} \u{2192} {}: {:+} \u{d7} {} B", fmt_num(default), fmt_num(value), fmt_num(units), fmt_num(slope.ram.round())),
        });
    }
    // A measured combination that failed and is exactly the requested features (e.g. a purpose on a
    // board that does not implement it)
    for m in footprint.measurements.iter().filter(|m| {
        m.profile == profile && m.overrides.is_empty() && m.features.len() > 1 && m.error.is_some()
    }) {
        if enabled_features(r.catalog, &measured.features, &m.features) == requested {
            failing.push((m.features.join(" + "), m.error.clone().unwrap_or_default()));
        }
    }
    let flash: i64 = parts.iter().map(|p| p.flash).sum();
    let ram: i64 = parts.iter().map(|p| p.ram).sum();
    let code: Option<i64> = parts.iter().map(|p| p.code).sum();
    let approximate = parts.iter().any(|p| p.approximate);
    let exact = parts.len() == 1 && unknown.is_empty() && failing.is_empty();
    Some(Estimate {
        flash: flash.max(0) as u64,
        ram: ram.max(0) as u64,
        code: code.map(|code| code.max(0) as u64),
        flash_capacity: r.board.memory.app_capacity(),
        ram_capacity: r.board.memory.ram_size,
        exact,
        approximate,
        parts,
        unknown,
        failing,
        requested,
    })
}

/// The measured build an estimate starts from (see [nearest_build])
struct NearestBuild<'a> {
    measurement: &'a Measurement,
    /// Its features, with what they enable ([enabled_features])
    enabled: Vec<String>,
    /// The features it has and the configuration has not, with their measured cost
    surplus: Vec<(String, Cost)>,
}

/// The measured build of a profile closest to a configuration (`requested`: its features beyond the
/// profile, with what they enable): the fewest features to add or take away, adding before taking
/// away (an estimate rather above than below), then the biggest build. A build with a feature to
/// take away whose cost is not known is passed over. Measuring each feature alone and adding the
/// costs counts twice what features share (both heaters, the SD card and the print jobs): a
/// measured combination (each purpose is measured) close to the configuration avoids most of it
#[allow(clippy::type_complexity)]
fn nearest_build<'a>(footprint: &'a Footprint, catalog: &Catalog, profile: &str, requested: &[String]) -> Option<NearestBuild<'a>> {
    let profile_features = catalog.board_of_profile(profile)?.profile(profile)?.features.clone();
    let mut candidates: Vec<(usize, usize, usize, &Measurement, Vec<String>)> = footprint
        .measurements
        .iter()
        .filter(|m| m.profile == profile && m.overrides.is_empty() && m.size.is_some())
        .map(|m| {
            let enabled = enabled_features(catalog, &profile_features, &m.features);
            // The negligible switches do not tell the builds apart
            let counts = |f: &&String| !NEGLIGIBLE.contains(&f.as_str());
            let missing = requested.iter().filter(|f| !enabled.contains(f)).filter(counts).count();
            let surplus = enabled.iter().filter(|f| !requested.contains(f)).filter(counts).count();
            (missing + surplus, surplus, usize::MAX - enabled.len(), m, enabled)
        })
        .collect();
    candidates.sort_by_key(|c| (c.0, c.1, c.2));
    candidates.into_iter().find_map(|(_, _, _, measurement, enabled)| {
        let mut surplus = Vec::new();
        for feature in enabled.iter().filter(|f| !requested.contains(f) && !NEGLIGIBLE.contains(&f.as_str())) {
            match footprint.feature_cost(catalog, profile, feature) {
                Some(cost) if cost.error.is_none() => surplus.push((feature.clone(), cost)),
                _ => return None,
            }
        }
        Some(NearestBuild { measurement, enabled, surplus })
    })
}

fn fmt_num(v: f64) -> String {
    if (v - v.round()).abs() < 1e-9 { format!("{v:.0}") } else { format!("{v:.2}") }
}

/// Bytes as KB with one decimal
pub fn kb(bytes: i64) -> String {
    format!("{:.1} KB", bytes as f64 / 1024.0)
}

/// The warnings of the size of a real build (`e` holds its sizes): as [issues], said of the build
pub fn real_issues(e: &Estimate) -> Vec<Issue> {
    let mut out = issues(e);
    for issue in out.iter_mut() {
        let message = match issue.code.as_str() {
            "flash-overflow" => crate::t!(
                "The firmware built takes {flash} of flash: it does not fit the {capacity} the board has for it",
                flash = kb(e.flash as i64),
                capacity = kb(e.flash_capacity as i64)
            ),
            "flash-high" => crate::t!(
                "The firmware built takes {flash} of flash, {percent} % of the {capacity} available",
                flash = kb(e.flash as i64),
                percent = format!("{:.0}", e.flash_ratio() * 100.0),
                capacity = kb(e.flash_capacity as i64)
            ),
            "ram-overflow" => crate::t!(
                "The static RAM of the firmware built is {ram}: more than the {capacity} of the board",
                ram = kb(e.ram as i64),
                capacity = kb(e.ram_capacity as i64)
            ),
            "ram-high" => crate::t!(
                "The static RAM of the firmware built is {ram} of {capacity}: only {free} left for the stacks",
                ram = kb(e.ram as i64),
                capacity = kb(e.ram_capacity as i64),
                free = kb(e.ram_free())
            ),
            _ => continue,
        };
        issue.message = message;
    }
    out
}

/// The warnings and notes of an estimate
pub fn issues(e: &Estimate) -> Vec<Issue> {
    let mut out = Vec::new();
    let mut warn = |code: &str, message: String| out.push(Issue { severity: Severity::Warning, code: code.into(), message, param: None, feature: None, url: None });
    let about = if e.exact { String::new() } else { crate::t!("about ") };
    if e.flash > e.flash_capacity as u64 {
        warn(
            "flash-overflow",
            crate::t!(
                "The firmware would take {about}{flash} of flash: it does not fit the {capacity} the board has for it",
                about = about,
                flash = kb(e.flash as i64),
                capacity = kb(e.flash_capacity as i64)
            ),
        );
    } else if e.flash_ratio() > FLASH_WARN {
        warn(
            "flash-high",
            crate::t!("The firmware would take {about}{flash} of flash, {percent} % of the {capacity} available", about = about, flash = kb(e.flash as i64), percent = format!("{:.0}", e.flash_ratio() * 100.0), capacity = kb(e.flash_capacity as i64)),
        );
    }
    if e.ram > e.ram_capacity as u64 {
        warn(
            "ram-overflow",
            crate::t!("The static RAM would be {about}{ram}: more than the {capacity} of the board (it would not link)", about = about, ram = kb(e.ram as i64), capacity = kb(e.ram_capacity as i64)),
        );
    } else if e.ram_ratio() > RAM_WARN || e.ram_free() < MIN_FREE_RAM {
        warn(
            "ram-high",
            crate::t!(
                "The static RAM would be {about}{ram} of {capacity}: only {free} left for the stacks",
                about = about,
                ram = kb(e.ram as i64),
                capacity = kb(e.ram_capacity as i64),
                free = kb(e.ram_free())
            ),
        );
    }
    for (feature, error) in &e.failing {
        out.push(Issue {
            severity: Severity::Warning,
            code: "feature-build-failed".into(),
            message: crate::t!("`{feature}` did not build on this profile when it was measured: {error}", feature = feature, error = error),
            param: None,
            // A combination is not one feature
            feature: (!feature.contains(" + ")).then(|| feature.clone()),
            url: None,
        });
    }
    for part in e.parts.iter().filter(|p| p.kind == PartKind::Param && p.ram.abs() >= PARAM_NOTE_RAM) {
        out.push(Issue {
            severity: Severity::Info,
            code: "param-ram".into(),
            message: crate::t!("{name}: {ram} of RAM ({detail})", name = part.name, ram = signed_kb(part.ram), detail = part.detail),
            param: Some(part.name.clone()),
            feature: None,
            url: None,
        });
    }
    out
}

/// `+1.2 KB` / `-0.5 KB`
pub fn signed_kb(bytes: i64) -> String {
    if bytes >= 0 { format!("+{}", kb(bytes)) } else { format!("\u{2212}{}", kb(-bytes)) }
}

/// A build to measure
#[derive(Clone, Debug, PartialEq)]
pub struct Job {
    pub board: String,
    pub measurement: Measurement,
}

/// The groups whose features are measured (the others are the profiles themselves, machine
/// presets and development tools)
fn measured_group(group: FeatureGroup) -> bool {
    !matches!(group, FeatureGroup::Board | FeatureGroup::Machine | FeatureGroup::Development)
}

/// The second value a sizing parameter is measured at: double, or half when the double exceeds its
/// range
pub fn probe_value(ty: &str, default: f64, max: Option<f64>) -> Option<f64> {
    let type_max = match ty {
        "u8" => 255.0,
        "u16" => 65_535.0,
        _ => f64::MAX,
    };
    let limit = max.unwrap_or(f64::MAX).min(type_max);
    let doubled = if default == 0.0 { 1024.0 } else { default * 2.0 };
    if doubled <= limit {
        Some(doubled)
    } else if default >= 2.0 {
        Some((default / 2.0).floor())
    } else {
        None
    }
}

/// The axes beyond X, Y, Z and E: alike, only the first is measured (the others cost the same)
pub const EXTRA_AXES: [&str; 9] =
    ["with-a-axis", "with-b-axis", "with-c-axis", "with-i-axis", "with-j-axis", "with-k-axis", "with-u-axis", "with-v-axis", "with-w-axis"];

/// Switches of measured features that cost nothing measurable (0 B when measured): not measured,
/// and counted as nothing in an estimate
pub const NEGLIGIBLE: [&str; 3] = ["bypass-hotend", "bypass-hotbed", "with-log"];

/// The features that move code to RAM (the hot paths of the motion): their cost is the code they
/// move, so it grows with the other features (input shaping, pressure advance, arcs...). Measured
/// alone on the motion stack it is half of what it is on a printer: they are measured on each
/// purpose too (see [plan])
pub const CODE_TO_RAM: [&str; 1] = ["motion-in-ram"];

/// The SD card bus features of the other bus (`with-sdio` on a board whose card is on SPI): not
/// built on the board
fn other_sd_bus(board: &crate::catalog::Board, feature: &str) -> bool {
    let all = ["with-sdio", "sd-card-uses-sdio", "sd-card-uses-spi"];
    all.contains(&feature) && !board.sd_card_bus.features().contains(&feature)
}

/// Whether a feature takes code of the board (it switches on something in a board crate,
/// `printhor-hwi_*`): its cost depends on the board. The cost of the others (the motion features,
/// the kinematics, the precision...) only depends on the target, and is measured once per target
fn board_dependent(catalog: &Catalog, feature: &str) -> bool {
    catalog
        .crates
        .get(FIRMWARE_CRATE)
        .and_then(|c| c.features.get(feature))
        .is_some_and(|entries| entries.iter().any(|e| e.starts_with("printhor-hwi_")))
}

/// Whether the board-independent features of a target are measured on this board: the first board
/// of the catalog with that target
fn reference_board(catalog: &Catalog, board: &crate::catalog::Board) -> bool {
    catalog.boards.iter().find(|b| b.target == board.target).is_some_and(|b| b.id == board.id)
}

/// Every build to measure for a profile. Only the first profile of a board (the bare board, a clean
/// base) is measured: the estimate of its other profiles counts their features on it. Starting
/// from the profile alone:
/// - the motion stack every machine has, as one block ([machine::STEPPER_MOTION]);
/// - each feature the board takes code for (`board_dependent`), with what it needs and what it
///   enables (its block, see `needs`), measured alone too: the base of its cost. The ones that only
///   depend on the target (the motion features, the kinematics, the precision, one extra axis), on
///   one board of each target only. Not the diagnostics (development aids);
/// - each purpose the board supports, with its default kinematics: a measured combination close
///   to most configurations (an estimate from it does not add up what features share). Also with
///   each feature that moves code to RAM ([CODE_TO_RAM]), whose cost grows with the code;
/// - on the board of the target that measures the board-independent features, each sizing
///   parameter at a second value (with the motion stack: what most of them size).
pub fn plan(catalog: &Catalog, profile_id: &str) -> Vec<Job> {
    let Some(board) = catalog.board_of_profile(profile_id) else { return vec![] };
    let Some(profile) = board.profile(profile_id) else { return vec![] };
    if board.profiles.first().is_none_or(|first| first.id != profile_id) {
        return vec![];
    }
    let reference = reference_board(catalog, board);
    let job = |m: Measurement| Job { board: board.id.clone(), measurement: m };
    let mut jobs = vec![job(Measurement::new(profile_id, &[]))];
    let Ok(locked) = features::resolve(&catalog.crates, FIRMWARE_CRATE, &profile.features) else { return jobs };
    let mut seen: BTreeSet<Vec<String>> = jobs.iter().map(|j| j.measurement.features.clone()).collect();
    let mut push = |jobs: &mut Vec<Job>, features: &[String]| {
        let m = Measurement::new(profile_id, features);
        if seen.insert(m.features.clone()) {
            jobs.push(job(m));
        }
    };
    // The motion stack the profile lacks, as a whole
    let stack = Footprint::missing_stack(catalog, profile_id);
    if !stack.is_empty() {
        push(&mut jobs, &stack);
    }
    // Features: the ones that can be added, without a clash with the profile
    for feature in &catalog.features {
        if !measured_group(feature.group)
            || feature.group == FeatureGroup::Diagnostics
            || locked.has(FIRMWARE_CRATE, &feature.name)
            || machine::STEPPER_MOTION.contains(&feature.name.as_str())
            || (EXTRA_AXES.contains(&feature.name.as_str()) && feature.name != EXTRA_AXES[0])
            || NEGLIGIBLE.contains(&feature.name.as_str())
            || board.broken_features.contains_key(&feature.name)
            // Forwarded to the board crates, but not implemented by this one (`motion-in-ram`: the
            // SKR Mini E3 only)
            || !machine::board_implements(catalog, board, &feature.name)
            || other_sd_bus(board, &feature.name)
            || Some(feature.name.as_str()) == Kinematics::Cartesian.feature()
            || !(reference || board_dependent(catalog, &feature.name))
        {
            continue;
        }
        let mut all = profile.features.clone();
        all.push(feature.name.clone());
        let Ok(resolved) = features::resolve(&catalog.crates, FIRMWARE_CRATE, &all) else { continue };
        // The conflicts of printhor, and the board's own (pins or timers it shares: the serial USB
        // of the MKS Robin Nano V1.2 is its serial port 1)
        let clash = catalog.features.iter().any(|f| {
            resolved.has(FIRMWARE_CRATE, &f.name) && f.conflicts.iter().any(|c| resolved.has(FIRMWARE_CRATE, c))
        }) || board.conflicts.iter().any(|c| c.features.iter().all(|f| resolved.has(FIRMWARE_CRATE, f)));
        if clash {
            continue;
        }
        // With what it needs, which is measured alone too (the base of its cost)
        let needed = needs(catalog, profile_id, &feature.name);
        // What the board does not build (the SD card bus without the card slot)
        if needed.iter().any(|f| board.broken_features.contains_key(f)) {
            continue;
        }
        if !needed.is_empty() {
            push(&mut jobs, &needed);
        }
        let mut with = needed;
        with.push(feature.name.clone());
        push(&mut jobs, &with);
    }
    // Each purpose, with its default kinematics
    for purpose in Purpose::ALL {
        if !machine::purpose_support(catalog, board, purpose).is_supported() {
            continue;
        }
        let mut spec = BuildSpec::new(&board.id, profile_id);
        spec.set_purpose(catalog, purpose);
        // A measurement adds features only: a purpose that switches some of the profile off (a
        // laser on a printer profile) is not measured on it
        if spec.profile != profile_id || !spec.removed_features.is_empty() {
            continue;
        }
        let mut combo = spec.extra_features.clone();
        // The Cartesian kinematics is printhor's default: explicit or not, the same build
        combo.retain(|f| Some(f.as_str()) != Kinematics::Cartesian.feature());
        if combo.len() > 1 {
            push(&mut jobs, &combo);
            // What moves code to RAM costs as much as the code it moves, which grows with the
            // features: on the purpose too, not only on the motion stack (an estimate from the
            // purpose then starts from it)
            for feature in CODE_TO_RAM {
                if machine::board_implements(catalog, board, feature) && !locked.has(FIRMWARE_CRATE, feature) {
                    let mut with = combo.clone();
                    with.push(feature.to_string());
                    push(&mut jobs, &with);
                }
            }
        }
    }
    // Sizing parameters, on the reference board of the target, with the motion stack: the
    // parameters of that build (on a bare board profile, the queues of the motion only exist with it)
    let mut spec = BuildSpec::new(&board.id, profile_id);
    spec.extra_features = stack.clone();
    if let (true, Ok(r)) = (reference, spec.resolve(catalog)) {
        for param in r.params().into_iter().filter(|p| p.footprint) {
            let ParamKind::Scalar { ty } = &param.kind else { continue };
            let Some(ParamValue::Scalar(default_text)) = r.default_value(param) else { continue };
            let Some(default) = parse_number(&default_text) else { continue };
            let Some(probe) = probe_value(ty, default, param.max) else { continue };
            let mut m = Measurement::new(profile_id, &stack);
            m.overrides.insert(param.name.clone(), fmt_num(probe));
            m.defaults.insert(param.name.clone(), default_text);
            jobs.push(job(m));
        }
    }
    jobs
}

#[cfg(test)]
mod tests {
    use super::*;

    fn real_catalog() -> Catalog {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../catalog/catalog.json");
        Catalog::from_json(&std::fs::read_to_string(path).expect("catalog.json")).expect("a valid catalog")
    }

    fn measured(profile: &str, features: &[&str], flash: u32, ram: u32) -> Measurement {
        let features: Vec<String> = features.iter().map(|s| s.to_string()).collect();
        let mut m = Measurement::new(profile, &features);
        m.size = Some(Size { flash, ram, code: None });
        m
    }

    fn sample() -> Footprint {
        let mut queue = measured("skr_pico_v1_fdm", &[], 250_000, 36_000);
        queue.overrides.insert("U_SEGMENT_QUEUE_SIZE".into(), "32".into());
        queue.defaults.insert("U_SEGMENT_QUEUE_SIZE".into(), "16".into());
        queue.size = Some(Size { flash: 250_000, ram: 36_000 + 16 * 200, code: None });
        let mut failed = Measurement::new("skr_pico_v1_fdm", &["with-laser-or-spindle".to_string()]);
        failed.error = Some("error[E0425]: cannot find value".into());
        Footprint {
            source: SourceInfo::default(),
            cargo_profile: "release-opt".into(),
            tree: None,
            measurements: vec![
                measured("skr_mini_e3_v3", &[], 240_000, 35_000),
                measured("skr_mini_e3_v3", &["with-laser-or-spindle"], 243_000, 35_200),
                measured("skr_mini_e3_v3", &["with-input-shaping"], 246_000, 35_100),
                measured("skr_pico_v1_fdm", &[], 250_000, 36_000),
                measured("skr_pico_v1_fdm", &["with-input-shaping"], 257_000, 36_400),
                measured("skr_pico_v1_fdm", &["with-input-shaping", "with-motion-core-xy-kinematics"], 258_500, 36_500),
                measured("skr_pico_v1_fdm", &["with-pressure-advance"], 251_500, 36_050),
                queue,
                failed,
            ],
        }
    }

    #[test]
    fn json_round_trips_one_measurement_per_line() {
        let footprint = sample();
        let json = footprint.to_json();
        assert_eq!(Footprint::from_json(&json).unwrap(), footprint);
        assert_eq!(json.lines().filter(|l| l.starts_with("{\"profile\"")).count(), footprint.measurements.len());
    }

    #[test]
    fn the_profile_alone_is_exact() {
        let catalog = real_catalog();
        let spec = BuildSpec::new("skr_pico_v1", "skr_pico_v1_fdm");
        let e = estimate(&sample(), &spec.resolve(&catalog).unwrap()).unwrap();
        assert!(e.exact);
        assert_eq!((e.flash, e.ram), (250_000, 36_000));
        assert_eq!(e.flash_capacity, 0x1ff000);
    }

    #[test]
    fn the_closest_measured_build_plus_deltas() {
        let catalog = real_catalog();
        let mut spec = BuildSpec::new("skr_pico_v1", "skr_pico_v1_fdm");
        spec.extra_features = vec!["with-input-shaping".into(), "with-motion-core-xy-kinematics".into(), "with-pressure-advance".into()];
        spec.overrides.insert("U_SEGMENT_QUEUE_SIZE".into(), ParamValue::Scalar("48".into()));
        let e = estimate(&sample(), &spec.resolve(&catalog).unwrap()).unwrap();
        // Base: the measured input shaping + Core-XY build; pressure advance (+1500/+50); the queue
        // 24 → 48 at 200 B per entry
        assert!(!e.exact);
        assert_eq!(e.parts[0].name, "with-input-shaping, with-motion-core-xy-kinematics");
        assert_eq!(e.flash, 258_500 + 1_500);
        assert_eq!(e.ram, 36_500 + 50 + 24 * 200);
        let notes = issues(&e);
        assert!(notes.iter().any(|i| i.code == "param-ram" && i.param.as_deref() == Some("U_SEGMENT_QUEUE_SIZE")), "{notes:?}");
    }

    /// Where the code ends adds up as the image does, when every measurement added tells it
    #[test]
    fn the_end_of_the_code_is_estimated_when_measured() {
        let catalog = real_catalog();
        let mut spec = BuildSpec::new("skr_pico_v1", "skr_pico_v1_fdm");
        spec.extra_features = vec!["with-input-shaping".into(), "with-motion-core-xy-kinematics".into(), "with-pressure-advance".into()];
        spec.overrides.insert("U_SEGMENT_QUEUE_SIZE".into(), ParamValue::Scalar("48".into()));
        let r = spec.resolve(&catalog).unwrap();
        let mut footprint = sample();
        for m in &mut footprint.measurements {
            if let Some(size) = &mut m.size {
                // The queue is RAM only: the same code
                size.code = Some(if m.overrides.is_empty() { size.flash - 20_000 } else { 230_000 });
            }
        }
        // Base 238 500, pressure advance +1500, the queue nothing
        assert_eq!(estimate(&footprint, &r).unwrap().code, Some(240_000));
        // A measurement without it: unknown
        let pa = footprint.measurements.iter_mut().find(|m| m.features == ["with-pressure-advance"]).unwrap();
        pa.size.as_mut().unwrap().code = None;
        assert_eq!(estimate(&footprint, &r).unwrap().code, None);
        assert_eq!(estimate(&sample(), &r).unwrap().code, None);
    }

    #[test]
    fn costs_fall_back_to_a_related_profile_and_report_failures() {
        let catalog = real_catalog();
        let fp = sample();
        // Not measured on the FDM profile: taken from the base profile of the same board
        let mut spec = BuildSpec::new("skr_pico_v1", "skr_pico_v1_fdm");
        spec.extra_features = vec!["with-coolant".into()];
        let e = estimate(&fp, &spec.resolve(&catalog).unwrap()).unwrap();
        assert_eq!(e.unknown, vec!["with-coolant"]);
        let cost = fp.feature_cost(&catalog, "skr_pico_v1_fdm", "with-input-shaping").unwrap();
        assert_eq!((cost.flash, cost.ram, cost.approximate), (7_000, 400, false));
        // A failed combination of requested features is reported
        let mut combo = Measurement::new("skr_pico_v1_fdm", &["with-input-shaping".to_string(), "with-pressure-advance".to_string()]);
        combo.error = Some("error: Not implemented".into());
        let mut with_combo = fp.clone();
        with_combo.measurements.push(combo);
        let mut both = BuildSpec::new("skr_pico_v1", "skr_pico_v1_fdm");
        both.extra_features = vec!["with-input-shaping".into(), "with-pressure-advance".into()];
        let e = estimate(&with_combo, &both.resolve(&catalog).unwrap()).unwrap();
        assert_eq!(e.failing, vec![("with-input-shaping + with-pressure-advance".to_string(), "error: Not implemented".to_string())]);
        // The laser failed on the FDM profile itself: reported, not taken from the base profile
        let cost = fp.feature_cost(&catalog, "skr_pico_v1_fdm", "with-laser-or-spindle").unwrap();
        assert!(cost.error.is_some());
        let cost = fp.feature_cost(&catalog, "mks_robin_nano", "with-laser-or-spindle");
        assert!(cost.is_none(), "another target: no estimate");
        // The laser alone on the FDM profile is the measured build: it does not build
        let mut laser = BuildSpec::new("skr_pico_v1", "skr_pico_v1_fdm");
        laser.extra_features = vec!["with-laser-or-spindle".into()];
        let e = estimate(&fp, &laser.resolve(&catalog).unwrap()).unwrap();
        assert_eq!(e.failing.len(), 1, "{:?}", e.failing);
        // With more features too: the configuration has everything the failed build had (the FDM
        // profile needs nothing for the laser), adding more does not make it build
        laser.extra_features.push("with-input-shaping".into());
        let e = estimate(&fp, &laser.resolve(&catalog).unwrap()).unwrap();
        assert_eq!(e.failing.len(), 1, "{:?}", e.failing);
        // A failed combination is not this configuration when it has more features
        let mut three = both.clone();
        three.extra_features.push("with-motion-core-xy-kinematics".into());
        let e = estimate(&with_combo, &three.resolve(&catalog).unwrap()).unwrap();
        assert!(e.failing.is_empty(), "{:?}", e.failing);
    }

    #[test]
    fn features_are_measured_on_a_machine() {
        let catalog = real_catalog();
        // The bare SKR Mini E3 profile has no motion: the arcs are measured on the motion stack
        let mut motion: Vec<String> = machine::STEPPER_MOTION.iter().map(|s| s.to_string()).collect();
        motion.sort();
        assert_eq!(needs(&catalog, "skr_mini_e3_v3", "with-arcs"), motion);
        let jobs = plan(&catalog, "skr_mini_e3_v3");
        let has = |features: &[String]| jobs.iter().any(|j| j.measurement.features == Measurement::new("skr_mini_e3_v3", features).features);
        assert!(has(&motion), "the motion stack alone: the base of the costs");
        let mut arcs = motion.clone();
        arcs.push("with-arcs".into());
        assert!(has(&arcs));
        // The SD card with its bus, the bus with the card
        let sd = needs(&catalog, "skr_mini_e3_v3", "with-sd-card");
        assert!(sd.contains(&"sd-card-uses-spi".to_string()) && sd.contains(&"with-spi".to_string()), "{sd:?}");
        assert!(needs(&catalog, "skr_mini_e3_v3", "sd-card-uses-spi").contains(&"with-sd-card".to_string()));
        // A motion profile (the MKS Robin Nano has X and Y): only what it lacks (Z)
        assert_eq!(needs(&catalog, "mks_robin_nano", "with-arcs"), ["with-z-axis"]);
        // A motion feature itself needs the rest of the stack: it only builds as a whole
        assert_eq!(needs(&catalog, "skr_mini_e3_v3", "with-x-axis"), ["with-motion", "with-motion-stepper", "with-y-axis", "with-z-axis"]);
    }

    /// printhor refuses the volumetric extrusion without the E axis (`compile_error!` in
    /// motion_config.rs, the "Requires with-e-axis" of its Cargo.toml): it is measured with it
    /// (without it, the build failed: studio-footprint, 2026-12-08)
    #[test]
    fn the_volumetric_extrusion_is_measured_with_the_extruder() {
        let catalog = real_catalog();
        let needed = needs(&catalog, "skr_mini_e3_v3", "with-volumetric-extrusion");
        assert!(needed.contains(&"with-e-axis".to_string()), "{needed:?}");
    }

    /// A feature that clashes on the board with one of its profile is not measured on it (it does
    /// not build): the serial USB of the MKS Robin Nano V1.2 is its serial port 1, in its profile
    #[test]
    fn a_feature_clashing_on_the_board_is_not_measured() {
        let catalog = real_catalog();
        let jobs = plan(&catalog, "mks_robin_nano_v1_2");
        assert!(!jobs.is_empty());
        assert!(!jobs.iter().any(|j| j.measurement.features.iter().any(|f| f == "with-serial-usb")));
    }

    /// The motion in RAM costs the code it moves: on the SKR it is measured on each purpose too,
    /// and the estimate of a printer with it starts from that build (on the motion stack alone it
    /// is half: the P3Steel firmware, 2026-12-11, estimated 25 % below its RAM)
    #[test]
    fn code_moved_to_ram_is_measured_on_each_purpose() {
        let catalog = real_catalog();
        let skr = catalog.board("skr_mini_e3_v3").unwrap();
        let jobs = plan(&catalog, &skr.profiles[0].id);
        let mut purposes = 0;
        for purpose in Purpose::ALL {
            if !machine::purpose_support(&catalog, skr, purpose).is_supported() {
                continue;
            }
            let mut spec = BuildSpec::new(&skr.id, &skr.profiles[0].id);
            spec.set_purpose(&catalog, purpose);
            let mut with: Vec<String> = spec.extra_features.iter().filter(|f| Some(f.as_str()) != Kinematics::Cartesian.feature()).cloned().collect();
            with.push("motion-in-ram".into());
            with.sort();
            assert!(jobs.iter().any(|j| j.measurement.features == with), "{purpose:?} with the motion in RAM");
            purposes += 1;
        }
        assert!(purposes > 1);
        // Nowhere else
        for board in catalog.boards.iter().filter(|b| b.id != skr.id) {
            assert!(!plan(&catalog, &board.profiles[0].id).iter().any(|j| j.measurement.features.iter().any(|f| f == "motion-in-ram")), "{}", board.id);
        }
    }

    /// A feature only some board crates implement is not measured on the others (`motion-in-ram`:
    /// the SKR Mini E3 only, off by default there, so measured as a feature it can add; on the
    /// others printhor refuses it, and the build failed)
    #[test]
    fn a_board_feature_is_measured_where_the_board_implements_it() {
        let catalog = real_catalog();
        let measures = |profile: &str| plan(&catalog, profile).iter().any(|j| j.measurement.features.iter().any(|f| f == "motion-in-ram"));
        let skr = catalog.board("skr_mini_e3_v3").unwrap();
        let base = features::resolve(&catalog.crates, FIRMWARE_CRATE, &skr.profiles[0].features).unwrap();
        assert!(!base.has(FIRMWARE_CRATE, "motion-in-ram"), "off in the base of the SKR");
        assert!(measures(&skr.profiles[0].id), "measured on the SKR, as a feature it can add");
        for board in catalog.boards.iter().filter(|b| b.id != "skr_mini_e3_v3") {
            assert!(!measures(&board.profiles[0].id), "{}", board.id);
        }
    }

    #[test]
    fn a_failure_on_the_motion_stack_applies_to_every_machine_with_it() {
        // The bare SKR Mini E3 profile: the I2C measured on the motion stack (as the plan does)
        // failed; an FDM printer has the stack, so it would fail too, whatever else it has
        let catalog = real_catalog();
        let mut with: Vec<String> = machine::STEPPER_MOTION.iter().map(|s| s.to_string()).collect();
        with.push("with-i2c".into());
        let mut failed = Measurement::new("skr_mini_e3_v3", &with);
        failed.error = Some("error[E0438]: const `I2C_FREQUENCY` is not a member of trait `HwiContract`".into());
        let footprint = Footprint {
            source: SourceInfo::default(),
            cargo_profile: "release-opt".into(),
            tree: None,
            measurements: vec![measured("skr_mini_e3_v3", &[], 206_512, 29_968), failed],
        };
        let cost = footprint.feature_cost(&catalog, "skr_mini_e3_v3", "with-i2c").unwrap();
        assert!(cost.error.is_some() && cost.with.len() == machine::STEPPER_MOTION.len());
        let mut spec = BuildSpec::new("skr_mini_e3_v3", "skr_mini_e3_v3");
        spec.set_purpose(&catalog, crate::machine::Purpose::Fdm);
        let e = estimate(&footprint, &spec.resolve(&catalog).unwrap()).unwrap();
        assert!(e.failure_applies(&cost), "a machine has the motion stack");
        // The bare profile alone (no motion): another build
        let bare = BuildSpec::new("skr_mini_e3_v3", "skr_mini_e3_v3");
        let e = estimate(&footprint, &bare.resolve(&catalog).unwrap()).unwrap();
        assert!(!e.failure_applies(&cost));
    }

    #[test]
    fn the_motion_stack_is_measured_and_counted_as_a_whole() {
        // The measurements of the older plan: each feature of the stack alone on the bare SKR
        // Mini E3 (none builds alone); the stack together builds
        let catalog = real_catalog();
        let mut ms = vec![measured("skr_mini_e3_v3", &[], 200_000, 20_000)];
        for f in machine::STEPPER_MOTION {
            let mut alone = Measurement::new("skr_mini_e3_v3", &[f.to_string()]);
            alone.error = Some("error[E0432]: unresolved import `hwa::controllers::MultiTimer`".into());
            ms.push(alone);
        }
        let stack: Vec<String> = machine::STEPPER_MOTION.iter().map(|s| s.to_string()).collect();
        let stack: Vec<&str> = stack.iter().map(String::as_str).collect();
        ms.push(measured("skr_mini_e3_v3", &stack, 260_000, 24_000));
        let footprint = Footprint { source: SourceInfo::default(), cargo_profile: "release-opt".into(), tree: None, measurements: ms };
        // Counted once, on its first feature
        let costs: Vec<i64> = machine::STEPPER_MOTION.iter().map(|f| footprint.feature_cost(&catalog, "skr_mini_e3_v3", f).unwrap().flash).collect();
        assert_eq!(costs.iter().sum::<i64>(), 60_000);
        let mut spec = BuildSpec::new("skr_mini_e3_v3", "skr_mini_e3_v3");
        spec.set_purpose(&catalog, crate::machine::Purpose::Fdm);
        let e = estimate(&footprint, &spec.resolve(&catalog).unwrap()).unwrap();
        assert!(e.failing.is_empty(), "{:?}", e.failing);
        // The plan measures the stack as a whole, never a feature of it alone
        let jobs = plan(&catalog, "skr_mini_e3_v3");
        assert!(jobs.iter().any(|j| j.measurement.features.len() == machine::STEPPER_MOTION.len() && machine::STEPPER_MOTION.iter().all(|f| j.measurement.features.iter().any(|g| g == f))));
        assert!(!jobs.iter().any(|j| j.measurement.features.len() == 1 && machine::STEPPER_MOTION.contains(&j.measurement.features[0].as_str())));
    }

    #[test]
    fn a_feature_that_failed_alone_on_the_bare_board_is_not_reported_on_a_machine() {
        // The case of the measurements of the older plan: `sd-card-uses-spi` measured alone on the
        // bare SKR Mini E3 profile (no motion) did not build; an FDM printer with it builds
        let catalog = real_catalog();
        let mut alone = Measurement::new("skr_mini_e3_v3", &["sd-card-uses-spi".to_string()]);
        alone.error = Some("error[E0432]: unresolved import `hwa::controllers::MultiTimer`".into());
        let footprint = Footprint {
            source: SourceInfo::default(),
            cargo_profile: "release-opt".into(),
            tree: None,
            measurements: vec![measured("skr_mini_e3_v3", &[], 206_512, 29_968), alone],
        };
        let mut spec = BuildSpec::new("skr_mini_e3_v3", "skr_mini_e3_v3");
        spec.set_purpose(&catalog, crate::machine::Purpose::Fdm);
        let r = spec.resolve(&catalog).unwrap();
        assert!(r.has_feature("sd-card-uses-spi"));
        let e = estimate(&footprint, &r).unwrap();
        assert!(e.failing.is_empty(), "{:?}", e.failing);
        assert!(!issues(&e).iter().any(|i| i.code == "feature-build-failed"));
    }

    #[test]
    fn warnings_on_flash_and_ram() {
        let mut e = Estimate {
            flash: 500_000,
            ram: 125_000,
            code: None,
            flash_capacity: 516_096,
            ram_capacity: 131_072,
            exact: false,
            approximate: false,
            parts: vec![],
            unknown: vec![],
            failing: vec![("with-laser-or-spindle".into(), "error".into())],
            requested: vec!["with-laser-or-spindle".into()],
        };
        let codes: Vec<String> = issues(&e).into_iter().map(|i| i.code).collect();
        assert_eq!(codes, ["flash-high", "ram-high", "feature-build-failed"]);
        e.flash = 600_000;
        e.ram = 140_000;
        let codes: Vec<String> = issues(&e).into_iter().map(|i| i.code).collect();
        assert_eq!(codes, ["flash-overflow", "ram-overflow", "feature-build-failed"]);
    }

    #[test]
    fn probe_values_stay_in_range() {
        assert_eq!(probe_value("u8", 16.0, Some(255.0)), Some(32.0));
        assert_eq!(probe_value("u8", 200.0, None), Some(100.0));
        assert_eq!(probe_value("usize", 64.0, Some(64.0)), Some(32.0));
        assert_eq!(probe_value("usize", 0.0, None), Some(1024.0));
    }

    /// The warnings of a real build tell it is the build, not an estimate
    #[test]
    fn the_warnings_of_a_real_build() {
        let fits = Estimate::built(200_000, 30_000, 256 * 1024, 128 * 1024);
        assert!(real_issues(&fits).is_empty());
        let big = Estimate::built(300_000, 30_000, 256 * 1024, 128 * 1024);
        let issues = real_issues(&big);
        assert_eq!(issues.len(), 1);
        assert_eq!(issues[0].code, "flash-overflow");
        assert!(issues[0].message.contains("built") && !issues[0].message.contains("about"), "{}", issues[0].message);
    }

    #[test]
    fn the_plan_of_a_profile() {
        let catalog = real_catalog();
        let with = |extra: &[&str]| {
            let mut f: Vec<String> = machine::STEPPER_MOTION.iter().chain(extra).map(|s| s.to_string()).collect();
            f.sort();
            f
        };
        // Only the first profile of a board (the bare board) is measured
        assert!(plan(&catalog, "skr_pico_v1_fdm").is_empty());
        // The SKR Mini E3: the first board of its target, everything
        let skr = plan(&catalog, "skr_mini_e3_v3");
        let has = |jobs: &[Job], features: &[String]| jobs.iter().any(|j| j.measurement.features == features && j.measurement.overrides.is_empty());
        assert!(has(&skr, &[]) && has(&skr, &with(&[])), "the clean base, then the motion stack");
        assert!(has(&skr, &with(&["float-point-f64-impl"])), "precisions are measured as additions");
        assert!(!has(&skr, &with(&["with-serial-usb"])), "already in the profile");
        // Pressure advance with the E axis, both measured
        assert!(has(&skr, &with(&["with-e-axis", "with-pressure-advance"])) && has(&skr, &with(&["with-e-axis"])));
        // A feature with what it enables: the print jobs with the SD card (and its bus), the probe with
        // the homing and the endstops; and those alone (the base of its cost)
        let sd = ["sd-card-uses-spi", "with-sd-card", "with-spi"];
        assert!(has(&skr, &with(&sd)) && has(&skr, &with(&[&sd[..], &["with-print-job"]].concat())));
        assert!(has(&skr, &with(&["with-endstops", "with-homing"])) && has(&skr, &with(&["with-endstops", "with-homing", "with-probe"])));
        // Not measured: the diagnostics, the other bus of the SD card, the features the board does
        // not build, the negligible switches, the extra axes but one
        for feature in ["debug-motion", "with-sdio", "with-i2c", "with-b-axis", "integration-test"] {
            assert!(!skr.iter().any(|j| j.measurement.features.iter().any(|f| f == feature)), "{feature}");
        }
        // (a negligible switch is in the measured machines that have it, not on its own)
        assert!(!has(&skr, &with(&["bypass-hotend"])));
        assert!(has(&skr, &with(&["with-a-axis"])));
        // No combination names the default kinematics
        assert!(!skr.iter().any(|j| j.measurement.features.len() > 1 && j.measurement.features.iter().any(|f| f == "with-motion-cartessian-kinematics")));
        // The sizing parameters at a second value, with the motion stack
        let packet = skr.iter().find(|j| j.measurement.overrides.contains_key("SERIAL_USB_PACKET_SIZE")).unwrap();
        assert_eq!(packet.measurement.features, with(&[]));
        // The queues of the motion too: the bare board has none, the motion stack measured brings them
        for queue in ["SEGMENT_QUEUE_SIZE", "U_SEGMENT_QUEUE_SIZE"] {
            let job = skr.iter().find(|j| j.measurement.overrides.contains_key(queue));
            assert!(job.is_some_and(|j| j.measurement.features == with(&[])), "{queue}");
        }
        // The SKR Pico (same target): only what takes code of the board, no parameters
        let pico = plan(&catalog, "skr_pico_v1");
        let names = |jobs: &[Job], feature: &str| jobs.iter().any(|j| j.measurement.features.iter().any(|f| f == feature));
        assert!(has(&pico, &[]) && names(&pico, "with-hot-end"));
        assert!(!names(&pico, "with-arcs") && !names(&pico, "with-sd-card"), "board-independent, or not on the board");
        assert!(pico.iter().all(|j| j.measurement.overrides.is_empty()));
        // Every job resolves
        for j in skr.iter().chain(&pico) {
            assert!(j.measurement.spec(&catalog).unwrap().resolve(&catalog).is_ok(), "{:?}", j.measurement);
        }
    }
}

#[cfg(test)]
mod real_measurements {
    use super::*;
    use crate::machine::Purpose;

    /// Every supported purpose of every board, with the measurements of the checkout: no feature of
    /// its default configuration is reported as failed to build. A build that does not fit the
    /// flash is a real limit of the board (the nucleo64-f410rb, 128 KB, as a printer), not a false
    /// failure
    #[test]
    fn no_false_build_failures_on_the_default_machines() {
        let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../../catalog/");
        let catalog = Catalog::from_json(&std::fs::read_to_string(format!("{dir}catalog.json")).unwrap()).unwrap();
        let Ok(json) = std::fs::read_to_string(format!("{dir}footprint.json")) else { return };
        let footprint = Footprint::from_json(&json).unwrap();
        let mut failures = Vec::new();
        for board in &catalog.boards {
            for profile in &board.profiles {
                for purpose in Purpose::ALL {
                    if !machine::purpose_support(&catalog, board, purpose).is_supported() {
                        continue;
                    }
                    let mut spec = BuildSpec::new(&board.id, &profile.id);
                    spec.set_purpose(&catalog, purpose);
                    let Ok(r) = spec.resolve(&catalog) else { continue };
                    if let Some(e) = estimate(&footprint, &r) {
                        for (feature, error) in e.failing.into_iter().filter(|(_, error)| !error.starts_with("does not fit")) {
                            failures.push(format!("{} {:?}: {feature}: {error}", profile.id, purpose));
                        }
                    }
                }
            }
        }
        assert!(failures.is_empty(), "{}", failures.join("\n"));
    }
}
