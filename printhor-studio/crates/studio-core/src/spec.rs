//! The build specification: what the user chose (board, profile, extra features, parameter
//! overrides), and everything derived from it for a build of the firmware: the cargo arguments,
//! the environment, a `.cargo/config.toml` snippet and the effective parameter values.

use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

use crate::catalog::{AXES, Board, Catalog, FIRMWARE_CRATE, Param, ParamKind, ParamValue, Profile};
use crate::features::{self, FeatureError, ResolvedFeatures};
use crate::machine::Purpose;

pub const SPEC_SCHEMA: u32 = 1;

fn spec_schema() -> u32 {
    SPEC_SCHEMA
}

/// Cargo profile of the firmware build (see the profiles of the printhor workspace)
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq, Eq, Hash)]
#[serde(rename_all = "kebab-case")]
pub enum CargoProfile {
    /// Size optimized, no debug assertions: the flashing build
    #[default]
    ReleaseOpt,
    /// Size optimized with debug assertions and overflow checks
    Release,
    /// Speed optimized (bigger)
    ReleaseSpeed,
    Dev,
}

impl CargoProfile {
    pub const ALL: [CargoProfile; 4] =
        [CargoProfile::ReleaseOpt, CargoProfile::Release, CargoProfile::ReleaseSpeed, CargoProfile::Dev];

    /// The `--profile` argument
    pub fn name(&self) -> &'static str {
        match self {
            CargoProfile::ReleaseOpt => "release-opt",
            CargoProfile::Release => "release",
            CargoProfile::ReleaseSpeed => "release-speed",
            CargoProfile::Dev => "dev",
        }
    }

    /// The directory of the artifacts under `target/<triple>/`
    pub fn dir(&self) -> &'static str {
        match self {
            CargoProfile::Dev => "debug",
            other => other.name(),
        }
    }

    pub fn label(&self) -> String {
        match self {
            CargoProfile::ReleaseOpt => crate::t!("Release, size optimized (recommended)"),
            CargoProfile::Release => crate::t!("Release with debug assertions"),
            CargoProfile::ReleaseSpeed => crate::t!("Release, speed optimized"),
            CargoProfile::Dev => crate::t!("Debug"),
        }
    }
}

/// Parameters renamed in the firmware, (old name, new name): the configurations saved before the
/// rename read as the new name, keeping the value
pub const RENAMED_PARAMS: &[(&str, &str)] = &[
    ("DEFAULT_WORLD_SIZE_WU", "DEFAULT_WORLD_SIZE_FU"),
    ("DEFAULT_WORLD_HOMING_POINT_WU", "DEFAULT_WORLD_ORIGIN_WU"),
];

/// The overrides with the renamed parameters under their new names ([RENAMED_PARAMS]). A value
/// saved under the new name wins over one under the old
fn renamed_overrides<'de, D: serde::Deserializer<'de>>(d: D) -> Result<BTreeMap<String, ParamValue>, D::Error> {
    let mut overrides = BTreeMap::<String, ParamValue>::deserialize(d)?;
    for (old, new) in RENAMED_PARAMS {
        if let Some(value) = overrides.remove(*old) {
            overrides.entry(new.to_string()).or_insert(value);
        }
    }
    Ok(overrides)
}

/// What the user configured. Serialized as the saved configuration (`.printhor.json`)
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct BuildSpec {
    #[serde(default = "spec_schema")]
    pub schema: u32,
    /// Name given by the user
    #[serde(default)]
    pub name: String,
    /// Board id
    pub board: String,
    /// Profile id
    pub profile: String,
    /// Firmware features added on top of the profile
    #[serde(default)]
    pub extra_features: Vec<String>,
    /// Fine-grained features of the profile switched off (see [profile_features])
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub removed_features: Vec<String>,
    /// Build-time parameter overrides, by parameter (env) name. A vector may set some axes only.
    /// The names of renamed parameters are read as the new ones ([RENAMED_PARAMS])
    #[serde(default, deserialize_with = "renamed_overrides")]
    pub overrides: BTreeMap<String, ParamValue>,
    #[serde(default)]
    pub cargo_profile: CargoProfile,
    /// `DEFMT_LOG` level when the build has `with-defmt` (off, error, warn, info, debug, trace)
    #[serde(default)]
    pub defmt_log: Option<String>,
    /// What the machine does (see [crate::machine]): it picked the profile and added features.
    /// `None` until chosen (configurations saved before it existed: inferred from the features)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub purpose: Option<Purpose>,
    /// The SD card image name the bootloader of the board looks for, when it depends on the
    /// board variant (see [crate::catalog::SdImageVariant]). `None`: the default of the board
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sd_image: Option<String>,
    /// The machine geometry as edited (operating area, margins, G-code origin): the world size,
    /// homing point and center overrides derive from it (see [crate::geometry])
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub geometry: Option<crate::geometry::GeometryLayout>,
}

#[derive(Clone, Debug, PartialEq, thiserror::Error)]
pub enum SpecError {
    #[error("unknown board `{0}`")]
    UnknownBoard(String),
    #[error("board `{board}` has no profile `{profile}`")]
    UnknownProfile { board: String, profile: String },
    #[error(transparent)]
    Feature(#[from] FeatureError),
    #[error("unknown parameter `{0}`")]
    UnknownParam(String),
    #[error("parameter `{param}` is a {expected}, the override is not")]
    Shape { param: String, expected: &'static str },
    #[error("invalid value `{value}` for `{name}`: {reason}")]
    InvalidValue { name: String, value: String, reason: String },
}

/// A specification checked against a catalog: the board, the profile and the resolved features
#[derive(Clone, Debug)]
pub struct ResolvedSpec<'a> {
    pub catalog: &'a Catalog,
    pub spec: &'a BuildSpec,
    pub board: &'a Board,
    pub profile: &'a Profile,
    /// The `--features` list: the board features, the fine-grained features of the profile left
    /// on, the extra ones, then the features they require (no duplicates). Older catalogs (no board
    /// features): the profile features, then the extra ones
    pub requested: Vec<String>,
    pub features: ResolvedFeatures,
    /// The fine-grained features of the profile ([profile_features])
    pub defaults: Vec<String>,
    /// The ones that are mandatory in the profile ([profile_required])
    pub required: Vec<String>,
}

/// The fine-grained features of a profile that are mandatory: reached from the profile through
/// entries without the `# default` marker of `Cargo.toml` ([crate::catalog::CrateFeatures::defaults]).
/// The others are recommended defaults (they can be switched off)
pub fn profile_required(catalog: &Catalog, board: &Board, profile: &Profile) -> BTreeSet<String> {
    let mut required = BTreeSet::new();
    if board.board_features.is_empty() {
        return required;
    }
    let Some(firmware) = catalog.crates.get(FIRMWARE_CRATE) else { return required };
    let atoms: BTreeSet<String> = profile_features(catalog, board, profile).into_iter().collect();
    let mut seen: BTreeSet<String> = BTreeSet::new();
    let mut stack: Vec<String> = profile.features.clone();
    while let Some(f) = stack.pop() {
        if !seen.insert(f.clone()) {
            continue;
        }
        if atoms.contains(&f) {
            required.insert(f.clone());
        }
        let meta = catalog
            .feature(&f)
            .is_some_and(|x| matches!(x.group, crate::catalog::FeatureGroup::Board | crate::catalog::FeatureGroup::Machine));
        if let (true, Some(members)) = (meta, firmware.features.get(&f)) {
            let marked = firmware.defaults.get(&f);
            stack.extend(members.iter().filter(|m| !marked.is_some_and(|d| d.contains(m))).cloned());
        }
    }
    required
}

/// Features a build gets because of others, read-only for the user: the print jobs read the SD
/// card, and the SD card is wired through SPI on every board (it does not build otherwise). Applied
/// until nothing changes (print jobs → SD card → SPI)
pub fn auto_requirements(board: &Board) -> [(&'static [&'static str], &'static [&'static str]); 2] {
    [(&["with-print-job"], &["with-sd-card"]), (&["with-sd-card"], board.sd_card_bus.features())]
}

/// Features the studio sets by itself (through [auto_requirements]) and the user never picks: on
/// exactly when what requires them is on, even if a profile lists them (the bus of the SD card)
pub const AUTOMATIC_FEATURES: &[&str] = &["sd-card-uses-spi", "sd-card-uses-sdio"];

/// Features printhor no longer has, which never changed the firmware: a configuration that still
/// lists them (saved before, imported, the build description of a published firmware) builds
/// without them, the same firmware (`adc-is-async`: every board reads its ADC asynchronously)
pub const RETIRED_FEATURES: &[&str] = &["adc-is-async"];

fn retired(feature: &str) -> bool {
    RETIRED_FEATURES.contains(&feature)
}

/// The fine-grained features of a profile: its features expanded through the board and machine
/// profiles of the firmware (`skr_pico_v1_fdm` → `skr_pico_v1_base` → `cartessian-fdm`
/// → `with-arcs`...), without the board features (always on) and without the kinematics features
/// (the specification picks one explicitly). Older catalogs (no board features): the profile
/// features as they are
pub fn profile_features(catalog: &Catalog, board: &Board, profile: &Profile) -> Vec<String> {
    if board.board_features.is_empty() {
        return profile.features.clone();
    }
    let crate_features = catalog.crates.get(FIRMWARE_CRATE).map(|c| &c.features);
    let mut out: Vec<String> = Vec::new();
    let mut seen: BTreeSet<String> = BTreeSet::new();
    fn walk(
        f: &str,
        catalog: &Catalog,
        board: &Board,
        crate_features: Option<&BTreeMap<String, Vec<String>>>,
        seen: &mut BTreeSet<String>,
        out: &mut Vec<String>,
    ) {
        if board.board_features.iter().any(|b| b == f) || !seen.insert(f.to_string()) {
            return;
        }
        let meta = catalog
            .feature(f)
            .is_some_and(|x| matches!(x.group, crate::catalog::FeatureGroup::Board | crate::catalog::FeatureGroup::Machine));
        match (meta, crate_features.and_then(|c| c.get(f))) {
            (true, Some(members)) => {
                for m in members {
                    walk(m, catalog, board, crate_features, seen, out);
                }
            }
            _ => {
                if !crate::machine::Kinematics::all_features().any(|k| k == f) && !AUTOMATIC_FEATURES.contains(&f) {
                    out.push(f.to_string());
                }
            }
        }
    }
    for f in &profile.features {
        walk(f, catalog, board, crate_features, &mut seen, &mut out);
    }
    out
}

impl BuildSpec {
    /// Switches a feature on or off: a feature of the profile is switched off through
    /// `removed_features`, any other one is added to or taken from `extra_features`
    pub fn set_feature(&mut self, catalog: &Catalog, feature: &str, on: bool) {
        // Never by hand: the features that require it decide
        let fine = catalog.board(&self.board).is_some_and(|b| !b.board_features.is_empty());
        if fine && AUTOMATIC_FEATURES.contains(&feature) {
            return;
        }
        let default = self.resolve(catalog).ok().is_some_and(|r| r.fine_grained() && r.is_profile_default(feature));
        self.extra_features.retain(|f| f != feature);
        self.removed_features.retain(|f| f != feature);
        if default {
            if !on {
                self.removed_features.push(feature.to_string());
            }
        } else if on {
            self.extra_features.push(feature.to_string());
        }
    }

    pub fn new(board: &str, profile: &str) -> Self {
        BuildSpec {
            schema: SPEC_SCHEMA,
            name: String::new(),
            board: board.to_string(),
            profile: profile.to_string(),
            extra_features: Vec::new(),
            removed_features: Vec::new(),
            overrides: BTreeMap::new(),
            cargo_profile: CargoProfile::default(),
            defmt_log: None,
            purpose: None,
            sd_image: None,
            geometry: None,
        }
    }

    pub fn from_json(json: &str) -> Result<Self, serde_json::Error> {
        serde_json::from_str(json)
    }

    pub fn to_json(&self) -> String {
        serde_json::to_string_pretty(self).expect("a spec always serializes")
    }

    /// The configuration file to keep (`.printhor.json`): every parameter of the build with its
    /// value (see [ResolvedSpec::all_values]), not only the overrides, so that it builds the same
    /// firmware when the defaults of printhor change. As it is when it does not resolve
    pub fn to_json_with_all_values(&self, catalog: &Catalog) -> String {
        let mut full = self.clone();
        if let Ok(resolved) = self.resolve(catalog) {
            full.overrides = resolved.all_values();
        }
        full.to_json()
    }

    /// Drops the overrides (or the axes of a vector) equal to the default of the build, as when
    /// they are edited: an imported configuration with every value (see
    /// [Self::to_json_with_all_values]) shows its real changes. Nothing changes when it does not
    /// resolve
    pub fn drop_default_overrides(&mut self, catalog: &Catalog) {
        let Ok(resolved) = self.resolve(catalog) else { return };
        let same = |a: &str, b: &str| match (parse_number(a), parse_number(b)) {
            (Some(a), Some(b)) => a == b,
            _ => a.trim() == b.trim(),
        };
        let mut kept = BTreeMap::new();
        for (name, value) in &self.overrides {
            let default = catalog.param(name).and_then(|p| resolved.default_value(p));
            match (value, default) {
                (ParamValue::Scalar(v), Some(ParamValue::Scalar(d))) if same(v, &d) => {}
                (ParamValue::Vector(values), Some(ParamValue::Vector(defaults))) if !values.contains_key("all") => {
                    let changed: BTreeMap<String, String> = values
                        .iter()
                        .filter(|(axis, v)| !defaults.get(*axis).is_some_and(|d| same(v, d)))
                        .map(|(axis, v)| (axis.clone(), v.clone()))
                        .collect();
                    if !changed.is_empty() {
                        kept.insert(name.clone(), ParamValue::Vector(changed));
                    }
                }
                _ => {
                    kept.insert(name.clone(), value.clone());
                }
            }
        }
        self.overrides = kept;
    }

    /// Takes out the features printhor no longer has ([RETIRED_FEATURES]): whether there were any
    pub fn drop_retired_features(&mut self) -> bool {
        let before = self.extra_features.len() + self.removed_features.len();
        self.extra_features.retain(|f| !retired(f));
        self.removed_features.retain(|f| !retired(f));
        self.extra_features.len() + self.removed_features.len() != before
    }

    /// A stable fingerprint of what the build depends on (the name excluded): a cache key
    pub fn fingerprint(&self) -> String {
        let mut normalized = self.clone();
        normalized.name.clear();
        // Where the image goes, not what is built
        normalized.sd_image = None;
        // How the geometry was edited: the build depends on the parameters it derives
        normalized.geometry = None;
        normalized.extra_features.sort();
        normalized.extra_features.dedup();
        // The same firmware with or without them
        normalized.drop_retired_features();
        let json = serde_json::to_string(&normalized).expect("a spec always serializes");
        // FNV-1a, 64 bits
        let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
        for byte in json.bytes() {
            hash ^= byte as u64;
            hash = hash.wrapping_mul(0x0100_0000_01b3);
        }
        format!("{hash:016x}")
    }

    pub fn resolve<'a>(&'a self, catalog: &'a Catalog) -> Result<ResolvedSpec<'a>, SpecError> {
        let board = catalog.board(&self.board).ok_or_else(|| SpecError::UnknownBoard(self.board.clone()))?;
        let profile = board.profile(&self.profile).ok_or_else(|| SpecError::UnknownProfile {
            board: self.board.clone(),
            profile: self.profile.clone(),
        })?;
        let defaults = profile_features(catalog, board, profile);
        let mut requested: Vec<String> = Vec::new();
        let push = |requested: &mut Vec<String>, feature: &String| {
            if !requested.contains(feature) {
                requested.push(feature.clone());
            }
        };
        if board.board_features.is_empty() {
            for feature in profile.features.iter().chain(self.extra_features.iter()).filter(|f| !retired(f)) {
                push(&mut requested, feature);
            }
        } else {
            for feature in &board.board_features {
                push(&mut requested, feature);
            }
            for feature in defaults.iter().filter(|f| !self.removed_features.contains(f)) {
                push(&mut requested, feature);
            }
            for feature in self.extra_features.iter().filter(|f| !AUTOMATIC_FEATURES.contains(&f.as_str()) && !retired(f)) {
                push(&mut requested, feature);
            }
            // The kinematics is always explicit: Cartesian (printhor's default) when none is chosen
            if !requested.iter().any(|f| crate::machine::Kinematics::all_features().any(|k| k == f.as_str()))
                && let Some(cartesian) = crate::machine::Kinematics::Cartesian.feature()
            {
                push(&mut requested, &cartesian.to_string());
            }
        }
        let mut features = features::resolve(&catalog.crates, FIRMWARE_CRATE, &requested)?;
        // What the features turned on require (print jobs: the SD card; the SD card: SPI), until
        // nothing changes
        if !board.board_features.is_empty() {
            let requirements = auto_requirements(board);
            for _ in 0..requirements.len() + 1 {
                let before = requested.len();
                for (when, required) in requirements {
                    if when.iter().any(|f| features.has(FIRMWARE_CRATE, f)) {
                        for r in required.iter().map(|r| r.to_string()) {
                            if !features.has(FIRMWARE_CRATE, &r) && catalog.crates.get(FIRMWARE_CRATE).is_some_and(|c| c.features.contains_key(&r)) {
                                push(&mut requested, &r);
                            }
                        }
                    }
                }
                if requested.len() == before {
                    break;
                }
                features = features::resolve(&catalog.crates, FIRMWARE_CRATE, &requested)?;
            }
        }
        let required = profile_required(catalog, board, profile).into_iter().collect();
        Ok(ResolvedSpec { catalog, spec: self, board, profile, requested, features, defaults, required })
    }
}

impl<'a> ResolvedSpec<'a> {
    /// Whether the firmware crate has a feature enabled (directly or through another feature)
    pub fn has_feature(&self, feature: &str) -> bool {
        self.features.has(FIRMWARE_CRATE, feature)
    }

    /// Whether the features are fine-grained (the board has its own features): every feature of
    /// the profile can be switched off
    pub fn fine_grained(&self) -> bool {
        !self.board.board_features.is_empty()
    }

    /// Whether the user chose a feature (on by the profile and not switched off, or added): the
    /// others enabled come with another feature (read-only)
    pub fn is_chosen(&self, feature: &str) -> bool {
        (self.defaults.iter().any(|f| f == feature) && !self.spec.removed_features.iter().any(|f| f == feature))
            || self.spec.extra_features.iter().any(|f| f == feature)
    }

    /// Whether a feature is mandatory in the profile (an entry without `# default`): read-only
    pub fn is_profile_required(&self, feature: &str) -> bool {
        self.required.iter().any(|f| f == feature)
    }

    /// Whether the studio sets a feature by itself ([AUTOMATIC_FEATURES]): read-only, on or off
    pub fn is_automatic(&self, feature: &str) -> bool {
        self.fine_grained() && AUTOMATIC_FEATURES.contains(&feature)
    }

    /// Whether a feature is one of the profile's (on by default)
    pub fn is_profile_default(&self, feature: &str) -> bool {
        self.defaults.iter().any(|f| f == feature)
    }

    /// The axes of this build (lower case, in `TVector` order), from the board crate features
    pub fn axes(&self) -> Vec<&'static str> {
        let board_features = self.features.of(&self.board.crate_name);
        AXES.iter()
            .copied()
            .filter(|axis| {
                let feature = format!("with-{axis}-axis");
                board_features.contains(&feature) || self.has_feature(&feature)
            })
            .collect()
    }

    /// The parameters compiled in this build: those of the hot-ends of the extruders it has
    /// (`HOT_END_1_PID_KP` only with more than one)
    pub fn params(&self) -> Vec<&'a Param> {
        let extruders = self.extruders();
        self.catalog
            .params_for(self.board, &self.features)
            .into_iter()
            .filter(|p| extruder_of(&p.name).is_none_or(|n| n < extruders))
            .collect()
    }

    /// The default of a parameter in this build, with vectors expanded to the build axes. One that
    /// inherits another ([Param::inherits]: the hot-ends of the extra extruders) has the value of
    /// that one in this build
    pub fn default_value(&self, param: &Param) -> Option<ParamValue> {
        if let Some(other) = param.inherits.as_deref().filter(|other| *other != param.name) {
            return self.catalog.param(other).and_then(|other| self.effective_value(other));
        }
        let value = param.effective_default(self.board, &self.features)?;
        Some(self.expand(value))
    }

    /// The value a build gets: the override over the default. Vectors are merged per axis
    pub fn effective_value(&self, param: &Param) -> Option<ParamValue> {
        let default = self.default_value(param);
        match (default, self.spec.overrides.get(&param.name)) {
            (default, None) => default,
            (Some(ParamValue::Vector(mut base)), Some(ParamValue::Vector(over))) => {
                let over = self.expand(ParamValue::Vector(over.clone()));
                if let ParamValue::Vector(over) = over {
                    base.extend(over);
                }
                Some(ParamValue::Vector(base))
            }
            (_, Some(over)) => Some(self.expand(over.clone())),
        }
    }

    /// Every parameter of the build with its value: the overrides, and the defaults (those of the
    /// checkout's `.cargo/config.toml` included) of the rest, and of the axes a vector override
    /// leaves out. A default computed from the features (`cfg!(...)`), or that a board must set,
    /// is not a value: it is left to the firmware
    pub fn all_values(&self) -> BTreeMap<String, ParamValue> {
        let mut values = self.spec.overrides.clone();
        for param in self.params() {
            let (ParamKind::Scalar { ty } | ParamKind::Vector { ty }) = &param.kind;
            let literal = |text: &String| check_value(ty, &param.name, text).is_ok();
            match self.default_value(param) {
                Some(ParamValue::Scalar(text)) if literal(&text) => {
                    values.entry(param.name.clone()).or_insert(ParamValue::Scalar(text));
                }
                Some(ParamValue::Vector(defaults)) => {
                    let defaults = defaults.into_iter().filter(|(_, v)| literal(v));
                    match values.entry(param.name.clone()) {
                        std::collections::btree_map::Entry::Vacant(entry) => {
                            let defaults: BTreeMap<String, String> = defaults.collect();
                            if !defaults.is_empty() {
                                entry.insert(ParamValue::Vector(defaults));
                            }
                        }
                        std::collections::btree_map::Entry::Occupied(mut entry) => {
                            if let ParamValue::Vector(over) = entry.get_mut()
                                && !over.contains_key("all")
                            {
                                for (axis, v) in defaults {
                                    over.entry(axis).or_insert(v);
                                }
                            }
                        }
                    }
                }
                _ => {}
            }
        }
        values
    }

    /// A numeric scalar value in this build
    pub fn scalar(&self, name: &str) -> Option<f64> {
        let param = self.catalog.param(name)?;
        match self.effective_value(param)? {
            ParamValue::Scalar(text) => parse_number(&text),
            ParamValue::Vector(_) => None,
        }
    }

    /// The extruders of this build (`NUM_EXTRUDERS`, `T0`...): 0 without an E axis
    pub fn extruders(&self) -> usize {
        match self.has_feature("with-e-axis") {
            true => self.scalar("NUM_EXTRUDERS").filter(|n| n.is_finite() && *n >= 1.0).map_or(1, |n| n.round() as usize),
            false => 0,
        }
    }

    /// The numeric values of a vector parameter in this build, by axis
    pub fn vector(&self, name: &str) -> BTreeMap<String, f64> {
        let Some(param) = self.catalog.param(name) else { return BTreeMap::new() };
        match self.effective_value(param) {
            Some(ParamValue::Vector(values)) => {
                values.into_iter().filter_map(|(axis, text)| parse_number(&text).map(|v| (axis, v))).collect()
            }
            _ => BTreeMap::new(),
        }
    }

    /// Expands the `all` key of a vector to the axes of the build, and drops the axes the build
    /// does not have (as `make_vector!` does with its `#[cfg(feature = "with-?-axis")]`)
    fn expand(&self, value: ParamValue) -> ParamValue {
        match value {
            ParamValue::Scalar(_) => value,
            ParamValue::Vector(values) => {
                let axes = self.axes();
                let mut out = BTreeMap::new();
                if let Some(all) = values.get("all") {
                    for axis in &axes {
                        out.insert(axis.to_string(), all.clone());
                    }
                }
                for (axis, v) in values {
                    if axis != "all" && axes.contains(&axis.as_str()) {
                        out.insert(axis, v);
                    }
                }
                ParamValue::Vector(out)
            }
        }
    }

    /// The build-time environment: every parameter of the build ([Self::all_values], vectors
    /// expanded to `<NAME>_<AXIS>`), so that the build does not depend on the defaults of the
    /// checkout, and `DEFMT_LOG`. Every value is checked against the parameter type
    pub fn env(&self) -> Result<BTreeMap<String, String>, SpecError> {
        let mut env = BTreeMap::new();
        for (name, value) in &self.all_values() {
            let param = self.catalog.param(name).ok_or_else(|| SpecError::UnknownParam(name.clone()))?;
            match (&param.kind, value) {
                (ParamKind::Scalar { ty }, ParamValue::Scalar(text)) => {
                    check_value(ty, name, text)?;
                    env.insert(name.clone(), env_literal(ty, text));
                }
                (ParamKind::Vector { ty }, ParamValue::Vector(values)) => {
                    for (axis, text) in values {
                        let var = format!("{}_{}", name, axis.to_uppercase());
                        if axis != "all" && !AXES.contains(&axis.as_str()) {
                            return Err(SpecError::InvalidValue {
                                name: var,
                                value: text.clone(),
                                reason: format!("unknown axis `{axis}`"),
                            });
                        }
                        check_value(ty, &var, text)?;
                        if axis == "all" {
                            for axis in self.axes() {
                                env.entry(format!("{}_{}", name, axis.to_uppercase()))
                                    .or_insert_with(|| env_literal(ty, text));
                            }
                        } else {
                            env.insert(var, env_literal(ty, text));
                        }
                    }
                }
                (ParamKind::Scalar { .. }, _) => {
                    return Err(SpecError::Shape { param: name.clone(), expected: "scalar" });
                }
                (ParamKind::Vector { .. }, _) => {
                    return Err(SpecError::Shape { param: name.clone(), expected: "vector" });
                }
            }
        }
        if self.has_feature("with-defmt") {
            let level = self.spec.defmt_log.clone().unwrap_or_else(|| "info".to_string());
            env.insert("DEFMT_LOG".to_string(), level);
        }
        Ok(env)
    }

    /// The arguments of `cargo` (run from the `printhor/` directory of the checkout)
    pub fn cargo_args(&self) -> Vec<String> {
        vec![
            "build".into(),
            "--profile".into(),
            self.spec.cargo_profile.name().into(),
            "--no-default-features".into(),
            "--features".into(),
            self.requested.join(","),
            "--target".into(),
            self.board.target.clone(),
            "--bin".into(),
            "printhor".into(),
        ]
    }

    /// The path of the firmware ELF, relative to the target directory
    pub fn artifact_path(&self) -> String {
        format!("{}/{}/printhor", self.board.target, self.spec.cargo_profile.dir())
    }

    /// The full command line, for a shell (POSIX quoting)
    pub fn command_line(&self) -> Result<String, SpecError> {
        let mut parts: Vec<String> =
            self.env()?.into_iter().map(|(k, v)| format!("{}={}", k, shell_quote(&v))).collect();
        parts.push("cargo".into());
        parts.extend(self.cargo_args().iter().map(|a| shell_quote(a)));
        Ok(parts.join(" "))
    }

    /// The full command line, for Windows PowerShell: the overrides as `$env:` assignments (they
    /// stay set in that PowerShell window), then cargo
    pub fn command_line_powershell(&self) -> Result<String, SpecError> {
        let mut lines: Vec<String> =
            self.env()?.into_iter().map(|(k, v)| format!("$env:{} = {}", k, powershell_string(&v))).collect();
        let args: Vec<String> = self.cargo_args().iter().map(|a| powershell_quote(a)).collect();
        lines.push(format!("cargo {}", args.join(" ")));
        Ok(lines.join("\n"))
    }

    /// The SD card image of the board for this configuration: its SD card method with the name the
    /// user chose ([BuildSpec::sd_image])
    pub fn sd_image(&self) -> Option<crate::catalog::SdImage> {
        self.board.flash.iter().find_map(|m| m.sd_image(self.spec.sd_image.as_deref()))
    }

    /// After the build, from `printhor/`: the binary image `firmware.bin` from the ELF (with
    /// `rust-objcopy`, of cargo-binutils), and the SD card image of the board when its bootloader
    /// wants another name (a copy) or the image encrypted (the MKS Robin Nano V1.x)
    pub fn bin_commands(&self, shell: Shell) -> String {
        let windows = shell == Shell::PowerShell;
        let elf = format!("../target/{}", self.artifact_path());
        let elf = if windows { elf.replace('/', "\\") } else { elf };
        let mut lines = vec![
            format!("# {}", crate::t!("The binary image (rust-objcopy: rustup component add llvm-tools, cargo install cargo-binutils)")),
            format!("rust-objcopy -O binary {elf} firmware.bin"),
        ];
        let Some(image) = self.sd_image() else { return lines.join("\n") };
        match image.encryption {
            Some(crate::catalog::SdEncryption::Mks) => {
                let name = &image.file_name;
                lines.push(format!(
                    "# {}",
                    crate::t!("{file}: the image encrypted for the MKS bootloader (as Marlin's encrypt_mks)", file = name)
                ));
                let key = crate::flash::MKS_KEY;
                if windows {
                    let bytes: Vec<String> = key.iter().map(|b| format!("0x{b:02X}")).collect();
                    lines.push(format!("[byte[]]$k = {}", bytes.join(",")));
                    lines.push("$b = [IO.File]::ReadAllBytes(\"$PWD\\firmware.bin\")".into());
                    lines.push("for ($i = 320; $i -lt [Math]::Min($b.Length, 31040); $i++) { $b[$i] = $b[$i] -bxor $k[$i -band 31] }".into());
                    lines.push(format!("[IO.File]::WriteAllBytes(\"$PWD\\{name}\", $b)"));
                } else {
                    let hex: String = key.iter().map(|b| format!("{b:02x}")).collect();
                    lines.push(format!(
                        "python3 -c 'import sys; k = bytes.fromhex(\"{hex}\"); b = bytearray(open(sys.argv[1], \"rb\").read()); \
                         b[320:31040] = bytes(x ^ k[(i + 320) & 31] for i, x in enumerate(b[320:31040])); \
                         open(sys.argv[2], \"wb\").write(b)' firmware.bin {name}"
                    ));
                }
            }
            None if image.file_name != "firmware.bin" => {
                lines.push(format!("# {}", crate::t!("{file}: the name the bootloader of the board looks for", file = image.file_name)));
                lines.push(if windows {
                    format!("Copy-Item firmware.bin {}", image.file_name)
                } else {
                    format!("cp firmware.bin {}", image.file_name)
                });
            }
            None => {}
        }
        lines.join("\n")
    }

    /// The overrides as a `.cargo/config.toml` `[env]` section. `force = true` because the
    /// checkout's own `[env]` would otherwise keep its values
    pub fn cargo_config_toml(&self) -> Result<String, SpecError> {
        let mut out = String::from("# Generated by Printhor Studio\n[env]\n");
        for (key, value) in self.env()? {
            out.push_str(&format!("{} = {{ value = {}, force = true }}\n", key, toml_string(&value)));
        }
        Ok(out)
    }
}

/// Parses a numeric value as written in the sources (`40_000`, `3950.0`, `-17.3`)
/// The extruder of a parameter of the hot-end of an extra extruder: 1 for `HOT_END_1_PID_KP`
pub fn extruder_of(name: &str) -> Option<usize> {
    let rest = name.strip_prefix("HOT_END_")?;
    let (n, _) = rest.split_once('_')?;
    n.parse().ok().filter(|n| *n >= 1)
}

pub fn parse_number(text: &str) -> Option<f64> {
    let cleaned: String = text.trim().chars().filter(|c| *c != '_').collect();
    let cleaned = cleaned
        .trim_end_matches("f32")
        .trim_end_matches("f64")
        .trim_end_matches("u8")
        .trim_end_matches("u16")
        .trim_end_matches("u32")
        .trim_end_matches("usize");
    cleaned.parse::<f64>().ok().filter(|v| v.is_finite())
}

/// A value as the build reads it (`const_env` parses it as a literal of the type of the parameter): a
/// number of a float type (`f32`, `f64`, `Real`) with its decimal point, `2000` as `2000.0`, which
/// `const_env` would take as an integer and fail
pub fn env_literal(ty: &str, text: &str) -> String {
    let text = text.trim();
    let float = matches!(ty.trim(), "f32" | "f64" | "Real");
    let integer = {
        let digits = text.strip_prefix('-').unwrap_or(text);
        !digits.is_empty() && digits.chars().all(|c| c.is_ascii_digit() || c == '_')
    };
    if float && integer { format!("{text}.0") } else { text.to_string() }
}

/// Checks that a value fits the Rust type of a parameter
pub fn check_value(ty: &str, name: &str, text: &str) -> Result<(), SpecError> {
    let invalid = |reason: String| SpecError::InvalidValue { name: name.to_string(), value: text.to_string(), reason };
    let text = text.trim();
    if text.is_empty() {
        return Err(invalid("empty".into()));
    }
    let ty = ty.trim();
    let integer_range = |min: i128, max: i128| -> Result<(), SpecError> {
        let cleaned: String = text.chars().filter(|c| *c != '_').collect();
        let value: i128 = cleaned.parse().map_err(|_| invalid("not an integer".into()))?;
        if value < min || value > max {
            return Err(invalid(format!("out of range {min}..={max}")));
        }
        Ok(())
    };
    match ty {
        "u8" => integer_range(0, u8::MAX as i128),
        "u16" => integer_range(0, u16::MAX as i128),
        "u32" | "usize" => integer_range(0, u32::MAX as i128),
        "u64" => integer_range(0, u64::MAX as i128),
        "i8" => integer_range(i8::MIN as i128, i8::MAX as i128),
        "i16" => integer_range(i16::MIN as i128, i16::MAX as i128),
        "i32" | "isize" => integer_range(i32::MIN as i128, i32::MAX as i128),
        "i64" => integer_range(i64::MIN as i128, i64::MAX as i128),
        "bool" => match text {
            "true" | "false" => Ok(()),
            _ => Err(invalid("expected true or false".into())),
        },
        t if t.contains("str") => {
            if text.contains('"') || text.contains('\\') || text.contains('\n') {
                Err(invalid("quotes, backslashes and new lines are not allowed".into()))
            } else {
                Ok(())
            }
        }
        // f32, f64, Real and the like
        _ => {
            let cleaned: String = text.chars().filter(|c| *c != '_').collect();
            match cleaned.parse::<f64>() {
                Ok(v) if v.is_finite() => Ok(()),
                _ => Err(invalid("not a number".into())),
            }
        }
    }
}

fn shell_quote(text: &str) -> String {
    if !text.is_empty()
        && text.chars().all(|c| c.is_ascii_alphanumeric() || "-_.,/=:+@%".contains(c))
    {
        text.to_string()
    } else {
        format!("'{}'", text.replace('\'', r"'\''"))
    }
}

/// The shell a command is written for
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Shell {
    /// sh, bash, zsh (Linux, macOS, Git Bash, WSL)
    Posix,
    /// Windows PowerShell
    PowerShell,
}

/// A PowerShell string literal (single quotes: no expansion; a quote is doubled)
fn powershell_string(text: &str) -> String {
    format!("'{}'", text.replace('\'', "''"))
}

/// A PowerShell argument of a native command: quoted unless plain (a comma would make an array,
/// `@` a splat, `$` a variable)
fn powershell_quote(text: &str) -> String {
    if !text.is_empty() && text.chars().all(|c| c.is_ascii_alphanumeric() || "-_./=:+".contains(c)) {
        text.to_string()
    } else {
        powershell_string(text)
    }
}

fn toml_string(text: &str) -> String {
    format!("\"{}\"", text.replace('\\', "\\\\").replace('"', "\\\""))
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::catalog::*;
    use crate::cfg::CfgExpr;

    /// The floats keep their decimal point: `const_env` reads `2000` as an integer
    #[test]
    fn float_parameters_are_exported_as_float_literals() {
        assert_eq!(env_literal("f32", "2000"), "2000.0");
        assert_eq!(env_literal("Real", "-30"), "-30.0");
        assert_eq!(env_literal("f32", "25.01"), "25.01");
        assert_eq!(env_literal("f32", "1e3"), "1e3");
        assert_eq!(env_literal("u16", "700"), "700");
        assert_eq!(env_literal("bool", "true"), "true");
    }

    fn table(features: &[(&str, &[&str])], optional: &[&str]) -> CrateFeatures {
        CrateFeatures {
            features: features
                .iter()
                .map(|(name, entries)| (name.to_string(), entries.iter().map(|e| e.to_string()).collect()))
                .collect(),
            optional_deps: optional.iter().map(|s| s.to_string()).collect(),
            defaults: Default::default(),
        }
    }

    fn definition(cfg: Option<&str>, default: ParamValue) -> ParamDefinition {
        ParamDefinition {
            krate: "printhor-hwi_test".into(),
            file: "hwi-boards/test/src/mod.rs".into(),
            line: 1,
            cfg: cfg.map(|c| CfgExpr::parse(c).unwrap()),
            default,
            docs: String::new(),
        }
    }

    fn scalar_param(name: &str, ty: &str, definitions: Vec<ParamDefinition>) -> Param {
        Param {
            name: name.into(),
            kind: ParamKind::Scalar { ty: ty.into() },
            group: ParamGroup::MotionTiming,
            label: name.into(),
            unit: None,
            advanced: false,
            help: None,
            min: None,
            max: None,
            config_default: None,
            footprint: false,
            inherits: None,
            definitions,
        }
    }

    fn vector(values: &[(&str, &str)]) -> ParamValue {
        ParamValue::Vector(values.iter().map(|(a, v)| (a.to_string(), v.to_string())).collect())
    }

    /// A small catalog: one board with a cartesian and a core-xy profile
    pub(crate) fn catalog() -> Catalog {
        let mut crates = BTreeMap::new();
        crates.insert(
            "printhor".to_string(),
            table(
                &[
                    ("with-motion", &["printhor-hwi_test?/with-motion"]),
                    ("with-x-axis", &["printhor-hwi_test?/with-x-axis"]),
                    ("with-y-axis", &["printhor-hwi_test?/with-y-axis"]),
                    ("with-z-axis", &["printhor-hwi_test?/with-z-axis"]),
                    ("with-e-axis", &["printhor-hwi_test?/with-e-axis"]),
                    ("with-motion-core-xy-kinematics", &["printhor-hwi_test?/with-motion-core-xy-kinematics"]),
                    ("with-defmt", &["printhor-hwi_test?/with-defmt"]),
                    ("with-eeprom", &[]),
                    ("with-probe", &[]),
                    ("with-trinamic", &[]),
                    ("with-input-shaping", &[]),
                    ("with-pressure-advance", &[]),
                    ("float-point-f32-impl", &[]),
                    ("float-point-f64-impl", &[]),
                    ("fixed-point-128-impl", &[]),
                    (
                        "test_board",
                        &["with-motion", "with-x-axis", "with-y-axis", "with-z-axis", "float-point-f32-impl", "printhor-hwi_test"],
                    ),
                    ("test_board_fdm", &["test_board", "with-e-axis", "with-eeprom", "with-probe"]),
                ],
                &["printhor-hwi_test"],
            ),
        );
        crates.insert(
            "printhor-hwi_test".to_string(),
            table(
                &[
                    ("with-motion", &[]),
                    ("with-x-axis", &[]),
                    ("with-y-axis", &[]),
                    ("with-z-axis", &[]),
                    ("with-e-axis", &[]),
                    ("with-motion-core-xy-kinematics", &[]),
                    ("with-defmt", &[]),
                ],
                &[],
            ),
        );
        let features = ["float-point-f32-impl", "float-point-f64-impl", "fixed-point-128-impl"]
            .iter()
            .map(|name| Feature {
                name: name.to_string(),
                description: String::new(),
                group: FeatureGroup::Precision,
                conflicts: ["float-point-f32-impl", "float-point-f64-impl", "fixed-point-128-impl"]
                    .iter()
                    .filter(|o| *o != name)
                    .map(|s| s.to_string())
                    .collect(),
            })
            .collect();
        let core_xy = Some(r#"feature = "with-motion-core-xy-kinematics""#);
        let cartesian = Some(r#"not(feature = "with-motion-core-xy-kinematics")"#);
        let mut speed = Param {
            kind: ParamKind::Vector { ty: "Real".into() },
            group: ParamGroup::Dynamics,
            ..scalar_param(
                "DEFAULT_MAX_SPEED_PS",
                "Real",
                vec![
                    definition(core_xy, vector(&[("x", "600.0"), ("y", "600.0"), ("z", "100.0"), ("e", "300.0")])),
                    definition(cartesian, vector(&[("x", "500.0"), ("y", "500.0"), ("z", "20.0"), ("e", "100.0")])),
                ],
            )
        };
        speed.unit = Some("mm/s".into());
        let params = vec![
            scalar_param("STEP_PLANNER_CLOCK_FREQUENCY", "u32", vec![definition(None, ParamValue::Scalar("40_000".into()))]),
            scalar_param(
                "MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY",
                "u32",
                vec![definition(None, ParamValue::Scalar("125".into()))],
            ),
            scalar_param("U_SEGMENT_QUEUE_SIZE", "u8", vec![definition(None, ParamValue::Scalar("16".into()))]),
            scalar_param("MACHINE_TYPE", "&'static str", vec![definition(None, ParamValue::Scalar("TEST".into()))]),
            speed,
            Param {
                kind: ParamKind::Vector { ty: "Real".into() },
                group: ParamGroup::Dynamics,
                ..scalar_param(
                    "DEFAULT_UNITS_PER_WU",
                    "Real",
                    vec![definition(None, vector(&[("x", "10.0"), ("y", "10.0"), ("z", "50.0"), ("e", "50.0")]))],
                )
            },
            Param {
                kind: ParamKind::Vector { ty: "u16".into() },
                group: ParamGroup::Dynamics,
                ..scalar_param("DEFAULT_MICRO_STEPS_PER_AXIS", "u16", vec![definition(None, vector(&[("all", "8")]))])
            },
            Param {
                kind: ParamKind::Vector { ty: "Real".into() },
                group: ParamGroup::Dynamics,
                ..scalar_param(
                    "DEFAULT_MAX_ACCEL_PS",
                    "Real",
                    vec![definition(None, vector(&[("x", "3000.0"), ("y", "3000.0"), ("z", "500.0"), ("e", "3000.0")]))],
                )
            },
            Param {
                kind: ParamKind::Vector { ty: "Real".into() },
                group: ParamGroup::Dynamics,
                ..scalar_param(
                    "DEFAULT_MAX_JERK_PS",
                    "Real",
                    vec![definition(None, vector(&[("x", "40000.0"), ("y", "40000.0"), ("z", "2000.0"), ("e", "200000.0")]))],
                )
            },
            Param {
                kind: ParamKind::Vector { ty: "Real".into() },
                group: ParamGroup::Geometry,
                ..scalar_param(
                    "DEFAULT_PROBE_OFFSET_FU",
                    "Real",
                    vec![definition(None, vector(&[("x", "33.0"), ("y", "-4.0"), ("z", "-4.8")]))],
                )
            },
            Param {
                group: ParamGroup::Dynamics,
                ..scalar_param(
                    "DEFAULT_CORNER_SPEED_CHANGE_PS",
                    "Real",
                    vec![definition(None, ParamValue::Scalar("7.0".into()))],
                )
            },
        ];
        Catalog {
            schema: CATALOG_SCHEMA,
            source: SourceInfo { version: "0.0.5".into(), git_rev: Some("abc".into()), dirty: false },
            boards: vec![Board {
                id: "test".into(),
                label: "Test board".into(),
                vendor: "Test".into(),
                mcu: "STM32G0B1RE".into(),
                core: "Cortex-M0+".into(),
                target: "thumbv6m-none-eabi".into(),
                status: Maturity::Functional,
                crate_name: "printhor-hwi_test".into(),
                board_features: vec![],
                board_source: None,
                resource_labels: BTreeMap::new(),
                conflicts: vec![],
                skip_defaults: vec![],
                sd_card_bus: Default::default(),
                broken_features: BTreeMap::new(),
                max_extruders: 1,
                extruder_conflicts: BTreeMap::new(),
                profiles: vec![
                    Profile {
                        id: "test_board".into(),
                        features: vec!["test_board".into()],
                        label: "CNC".into(),
                        description: String::new(),
                    },
                    Profile {
                        id: "test_board_fdm".into(),
                        features: vec!["test_board_fdm".into()],
                        label: "FDM".into(),
                        description: String::new(),
                    },
                ],
                memory: Memory { flash_base: 0x0800_0000, flash_size: 512 * 1024, app_offset: 8 * 1024, ram_size: 128 * 1024 },
                flash: vec![FlashMethod::SdCard { file_name: "firmware.bin".into(), renamed_to: Some("FIRMWARE.CUR".into()), encryption: None, variants: Vec::new() }],
                cfg_board: None,
                usb: Some(crate::catalog::UsbDevice { vendor_id: 0xc0de, product_id: 0xcafe, reset_interface: false }),
                machine_board: Some("TEST_BOARD".into()),
                step_engine: None,
                notes: vec![],
            }],
            features,
            crates,
            params,
            warnings: vec![],
            peripherals: vec![],
        }
    }

    #[test]
    fn resolves_the_profile_and_the_extra_features() {
        let catalog = catalog();
        let mut spec = BuildSpec::new("test", "test_board_fdm");
        spec.extra_features = vec!["with-defmt".into(), "with-eeprom".into()];
        let r = spec.resolve(&catalog).unwrap();
        assert_eq!(r.requested, ["test_board_fdm", "with-defmt", "with-eeprom"]);
        assert_eq!(r.axes(), ["e", "x", "y", "z"]);
        assert!(r.has_feature("with-probe"));
        assert_eq!(
            r.cargo_args().join(" "),
            "build --profile release-opt --no-default-features --features test_board_fdm,with-defmt,with-eeprom \
             --target thumbv6m-none-eabi --bin printhor"
        );
        assert_eq!(r.artifact_path(), "thumbv6m-none-eabi/release-opt/printhor");
        assert!(matches!(BuildSpec::new("nope", "x").resolve(&catalog), Err(SpecError::UnknownBoard(_))));
        assert!(matches!(BuildSpec::new("test", "x").resolve(&catalog), Err(SpecError::UnknownProfile { .. })));
    }

    #[test]
    fn defaults_follow_the_cfg_of_the_build() {
        let catalog = catalog();
        let cartesian = BuildSpec::new("test", "test_board");
        let r = cartesian.resolve(&catalog).unwrap();
        // No E axis in this profile: dropped from the vector
        assert_eq!(r.vector("DEFAULT_MAX_SPEED_PS"), [("x".into(), 500.0), ("y".into(), 500.0), ("z".into(), 20.0)].into());
        assert_eq!(r.scalar("STEP_PLANNER_CLOCK_FREQUENCY"), Some(40000.0));
        // `all` expands to the axes of the build
        assert_eq!(r.vector("DEFAULT_MICRO_STEPS_PER_AXIS").len(), 3);

        let mut core_xy = BuildSpec::new("test", "test_board");
        core_xy.extra_features = vec!["with-motion-core-xy-kinematics".into()];
        let r = core_xy.resolve(&catalog).unwrap();
        assert_eq!(r.vector("DEFAULT_MAX_SPEED_PS")["x"], 600.0);
    }

    #[test]
    fn the_binary_image_by_hand_follows_the_sd_card_of_the_board() {
        use crate::catalog::{FlashMethod, SdEncryption, SdImageVariant};
        let mut catalog = catalog();
        let spec = BuildSpec::new("test", "test_board");
        // The test board writes firmware.bin: only rust-objcopy
        let posix = spec.resolve(&catalog).unwrap().bin_commands(Shell::Posix);
        assert!(posix.contains("rust-objcopy -O binary ../target/thumbv6m-none-eabi/release-opt/printhor firmware.bin"), "{posix}");
        assert_eq!(posix.lines().count(), 2, "{posix}");

        // Another name, by the display: a copy with the chosen one
        let variant = |name: &str| SdImageVariant { file_name: name.into(), label: name.into(), renamed_to: None };
        catalog.boards[0].flash = vec![FlashMethod::SdCard {
            file_name: "Robin_nano35.bin".into(),
            renamed_to: None,
            encryption: None,
            variants: vec![variant("Robin_nano35.bin"), variant("Robin_nano43.bin")],
        }];
        let mut spec = spec;
        spec.sd_image = Some("Robin_nano43.bin".into());
        let r = spec.resolve(&catalog).unwrap();
        assert!(r.bin_commands(Shell::Posix).ends_with("cp firmware.bin Robin_nano43.bin"));
        let ps = r.bin_commands(Shell::PowerShell);
        assert!(ps.contains("rust-objcopy -O binary ..\\target\\thumbv6m-none-eabi\\release-opt\\printhor firmware.bin"), "{ps}");
        assert!(ps.ends_with("Copy-Item firmware.bin Robin_nano43.bin"), "{ps}");
        // A name the board does not have: its default
        spec.sd_image = Some("nope.bin".into());
        assert!(spec.resolve(&catalog).unwrap().bin_commands(Shell::Posix).ends_with("cp firmware.bin Robin_nano35.bin"));

        // Encrypted (MKS V1.x)
        if let FlashMethod::SdCard { encryption, .. } = &mut catalog.boards[0].flash[0] {
            *encryption = Some(SdEncryption::Mks);
        }
        spec.sd_image = None;
        let r = spec.resolve(&catalog).unwrap();
        let posix = r.bin_commands(Shell::Posix);
        assert!(posix.contains("python3 -c 'import sys; k = bytes.fromhex(\"a3bdad0d"), "{posix}");
        assert!(posix.ends_with("' firmware.bin Robin_nano35.bin"), "{posix}");
        let ps = r.bin_commands(Shell::PowerShell);
        assert!(ps.contains("[byte[]]$k = 0xA3,0xBD,"), "{ps}");
        assert!(ps.ends_with("[IO.File]::WriteAllBytes(\"$PWD\\Robin_nano35.bin\", $b)"), "{ps}");
    }

    #[test]
    fn renamed_parameters_load_under_the_new_name() {
        let json = r#"{"board": "b", "profile": "p", "overrides": {
            "DEFAULT_WORLD_SIZE_WU": {"x": "300"},
            "DEFAULT_WORLD_HOMING_POINT_WU": {"x": "-5"},
            "DEFAULT_WORLD_ORIGIN_WU": {"x": "-7"}
        }}"#;
        let spec = BuildSpec::from_json(json).unwrap();
        assert_eq!(spec.overrides.keys().collect::<Vec<_>>(), ["DEFAULT_WORLD_ORIGIN_WU", "DEFAULT_WORLD_SIZE_FU"]);
        assert_eq!(spec.overrides["DEFAULT_WORLD_SIZE_FU"], vector(&[("x", "300")]));
        // The value under the new name wins
        assert_eq!(spec.overrides["DEFAULT_WORLD_ORIGIN_WU"], vector(&[("x", "-7")]));
    }

    #[test]
    fn overrides_merge_per_axis_and_reach_the_environment() {
        let catalog = catalog();
        let mut spec = BuildSpec::new("test", "test_board");
        spec.overrides.insert("DEFAULT_MAX_SPEED_PS".into(), vector(&[("x", "450")]));
        spec.overrides.insert("STEP_PLANNER_CLOCK_FREQUENCY".into(), ParamValue::Scalar("50000".into()));
        spec.overrides.insert("DEFAULT_MICRO_STEPS_PER_AXIS".into(), vector(&[("all", "16"), ("z", "4")]));
        spec.overrides.insert("MACHINE_TYPE".into(), ParamValue::Scalar("My Ender 3".into()));
        let r = spec.resolve(&catalog).unwrap();
        let speed = r.vector("DEFAULT_MAX_SPEED_PS");
        assert_eq!((speed["x"], speed["y"]), (450.0, 500.0));
        let env = r.env().unwrap();
        // A float, with its decimal point (const_env reads `450` as an integer)
        assert_eq!(env["DEFAULT_MAX_SPEED_PS_X"], "450.0");
        // The other axes with their default: the build does not depend on the checkout's
        assert_eq!(env["DEFAULT_MAX_SPEED_PS_Y"], "500.0");
        assert_eq!(env["STEP_PLANNER_CLOCK_FREQUENCY"], "50000");
        assert_eq!(env["DEFAULT_MICRO_STEPS_PER_AXIS_X"], "16");
        assert_eq!(env["DEFAULT_MICRO_STEPS_PER_AXIS_Z"], "4");
        assert!(!env.contains_key("DEFMT_LOG"));
        let line = r.command_line().unwrap();
        assert!(line.contains("MACHINE_TYPE='My Ender 3'"), "{line}");
        assert!(line.contains(" cargo build --profile release-opt"), "{line}");
        let ps = r.command_line_powershell().unwrap();
        assert!(ps.contains("$env:MACHINE_TYPE = 'My Ender 3'\n"), "{ps}");
        assert!(ps.lines().last().unwrap().starts_with("cargo build --profile release-opt --no-default-features --features "), "{ps}");
        assert_eq!(powershell_quote("a,b"), "'a,b'");
        assert_eq!(powershell_string("it's"), "'it''s'");
        let toml = r.cargo_config_toml().unwrap();
        assert!(toml.contains("STEP_PLANNER_CLOCK_FREQUENCY = { value = \"50000\", force = true }"), "{toml}");
    }

    #[test]
    fn invalid_overrides_are_rejected() {
        let catalog = catalog();
        let env_of = |name: &str, value: ParamValue| {
            let mut spec = BuildSpec::new("test", "test_board");
            spec.overrides.insert(name.into(), value);
            spec.resolve(&catalog).unwrap().env()
        };
        assert!(matches!(env_of("STEP_PLANNER_CLOCK_FREQUENCY", ParamValue::Scalar("fast".into())), Err(SpecError::InvalidValue { .. })));
        assert!(matches!(env_of("U_SEGMENT_QUEUE_SIZE", ParamValue::Scalar("300".into())), Err(SpecError::InvalidValue { .. })));
        assert!(matches!(env_of("DEFAULT_MAX_SPEED_PS", vector(&[("q", "1")])), Err(SpecError::InvalidValue { .. })));
        assert!(matches!(env_of("DEFAULT_MAX_SPEED_PS", ParamValue::Scalar("1".into())), Err(SpecError::Shape { .. })));
        assert!(matches!(env_of("NOPE", ParamValue::Scalar("1".into())), Err(SpecError::UnknownParam(_))));
        assert!(matches!(env_of("MACHINE_TYPE", ParamValue::Scalar("a\"b".into())), Err(SpecError::InvalidValue { .. })));
    }

    #[test]
    fn defmt_log_only_with_defmt() {
        let catalog = catalog();
        let mut spec = BuildSpec::new("test", "test_board");
        spec.extra_features = vec!["with-defmt".into()];
        assert_eq!(spec.resolve(&catalog).unwrap().env().unwrap()["DEFMT_LOG"], "info");
        spec.defmt_log = Some("off".into());
        assert_eq!(spec.resolve(&catalog).unwrap().env().unwrap()["DEFMT_LOG"], "off");
    }

    #[test]
    fn fingerprint_ignores_the_name_and_feature_order() {
        let mut a = BuildSpec::new("test", "test_board");
        a.extra_features = vec!["b".into(), "a".into()];
        let mut b = a.clone();
        b.name = "other".into();
        b.extra_features = vec!["a".into(), "b".into(), "a".into()];
        assert_eq!(a.fingerprint(), b.fingerprint());
        b.cargo_profile = CargoProfile::Release;
        assert_ne!(a.fingerprint(), b.fingerprint());
        let json = a.to_json();
        assert_eq!(BuildSpec::from_json(&json).unwrap(), a);
    }

    #[test]
    fn numbers_as_written_in_the_sources() {
        assert_eq!(parse_number("40_000"), Some(40000.0));
        assert_eq!(parse_number("-17.3"), Some(-17.3));
        assert_eq!(parse_number("3950.0f32"), Some(3950.0));
        assert_eq!(parse_number("todo!()"), None);
    }

    fn real_catalog() -> Catalog {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../catalog/catalog.json");
        Catalog::from_json(&std::fs::read_to_string(path).expect("catalog.json")).expect("a valid catalog")
    }

    /// Every board and profile builds with every parameter set: the defaults that are values are
    /// valid ones, and the computed ones (`cfg!(...)`, `todo!()`) are left out
    #[test]
    fn every_build_sets_every_parameter() {
        let catalog = real_catalog();
        for board in &catalog.boards {
            for profile in &board.profiles {
                let spec = BuildSpec::new(&board.id, &profile.id);
                let r = spec.resolve(&catalog).expect("a default configuration resolves");
                let env = r.env().unwrap_or_else(|e| panic!("{}/{}: {e}", board.id, profile.id));
                let values = r.all_values();
                assert!(!values.is_empty(), "{}/{}: no parameters", board.id, profile.id);
                for value in env.values() {
                    assert!(!value.contains("todo") && !value.contains("cfg"), "{}/{}: {value}", board.id, profile.id);
                }
                // Every parameter of the build with a value is in the environment
                for (name, value) in &values {
                    match value {
                        ParamValue::Scalar(_) => assert!(env.contains_key(name), "{name}"),
                        ParamValue::Vector(axes) => {
                            for axis in axes.keys() {
                                assert!(env.contains_key(&format!("{}_{}", name, axis.to_uppercase())), "{name} {axis}");
                            }
                        }
                    }
                }
            }
        }
    }

    /// The configuration file keeps every value, and importing it shows only the real changes
    #[test]
    fn the_configuration_file_keeps_every_value() {
        let catalog = real_catalog();
        let board = catalog.boards.iter().find(|b| b.id == "skr_mini_e3_v3").expect("the SKR Mini E3 V3");
        // An FDM printer
        let mut spec = BuildSpec::new(&board.id, &board.profiles[0].id);
        spec.extra_features = ["with-motion", "with-motion-stepper", "with-x-axis", "with-y-axis", "with-z-axis", "with-e-axis",
            "with-hot-end", "with-hot-bed", "with-probe", "with-homing", "with-endstops", "with-trinamic"]
            .map(String::from)
            .to_vec();
        let r = spec.resolve(&catalog).unwrap();
        let vector = r.params().into_iter().find(|p| p.is_vector() && r.default_value(p).is_some()).expect("a vector").name.clone();
        let scalar = r
            .params()
            .into_iter()
            .find(|p| matches!(&p.kind, ParamKind::Scalar { ty } if ty == "f32") && r.default_value(p).is_some())
            .expect("an f32 scalar")
            .name
            .clone();
        spec.overrides.insert(scalar.clone(), ParamValue::Scalar("12345.5".into()));
        spec.overrides.insert(vector.clone(), ParamValue::Vector([("x".to_string(), "321".to_string())].into()));
        let changes = spec.overrides.clone();

        let saved = BuildSpec::from_json(&spec.to_json_with_all_values(&catalog)).unwrap();
        let r = spec.resolve(&catalog).unwrap();
        assert!(saved.overrides.len() > changes.len() + 10, "every parameter: {}", saved.overrides.len());
        assert_eq!(saved.overrides, r.all_values());
        assert_eq!(saved.overrides[&scalar], ParamValue::Scalar("12345.5".into()));
        // The vector keeps the change and gets the default of the other axes
        let ParamValue::Vector(axes) = &saved.overrides[&vector] else { panic!("a vector") };
        assert_eq!(axes["x"], "321");
        assert!(axes.len() > 1);
        // It builds the same firmware
        assert_eq!(saved.resolve(&catalog).unwrap().env().unwrap(), r.env().unwrap());

        // Imported: only the changes remain overrides
        let mut imported = saved;
        imported.drop_default_overrides(&catalog);
        assert_eq!(imported.overrides, changes);
    }
}
