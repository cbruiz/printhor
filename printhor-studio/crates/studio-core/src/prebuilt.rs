//! Prebuilt firmwares: the builds that the `Firmwares` workflow of the repository publishes to its
//! `firmware-builds` branch (see `tools/cicd_build_firmware.sh` and `.github/workflows/firmwares.yml`).
//!
//! - [PrebuiltIndex]: `index.json`, the builds published (frame, board, version, channel, purpose);
//! - [BuildInfo]: the `.txt` of a build, what it was built with (features and parameters);
//! - [spec_from_info]: the configuration of the studio that builds the same firmware, so that every
//!   step shows the settings of the prebuilt firmware.

use serde::{Deserialize, Serialize};
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use crate::catalog::{AXES, Catalog, FIRMWARE_CRATE, ParamKind, ParamValue};
use crate::features;
use crate::machine::{Purpose, profile_for};
use crate::spec::{AUTOMATIC_FEATURES, BuildSpec, CargoProfile, parse_number, profile_features};

/// Where the builds are published: the `firmware-builds` branch, as raw files (served with CORS)
pub const PUBLISH_BASE_URL: &str = "https://raw.githubusercontent.com/cbruiz/printhor/firmware-builds/";

/// The release channel of a build, from a segment of the branch it was built from: `beta` → beta,
/// `release` → final, `dev` or `dev-…` → dev (`tools/cicd_build_firmware.sh --channel`)
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[serde(rename_all = "lowercase")]
pub enum Channel {
    Final,
    Beta,
    Dev,
}

impl Channel {
    pub const ALL: [Channel; 3] = [Channel::Final, Channel::Beta, Channel::Dev];

    /// As written in the files (`final`, `beta`, `dev`)
    pub fn code(&self) -> &'static str {
        match self {
            Channel::Final => "final",
            Channel::Beta => "beta",
            Channel::Dev => "dev",
        }
    }

    pub fn from_code(code: &str) -> Option<Channel> {
        Channel::ALL.into_iter().find(|c| c.code() == code.trim())
    }

    pub fn label(&self) -> String {
        match self {
            Channel::Final => crate::t!("Final"),
            Channel::Beta => crate::t!("Beta"),
            Channel::Dev => crate::t!("Development"),
        }
    }
}

/// The purpose of a build that does not tell it: the builds published before the purpose was
/// recorded are all FDM printers
pub const DEFAULT_PURPOSE: Purpose = Purpose::Fdm;

/// The purpose of a build by its id ([Purpose::id]: `fdm`, `robot-arm`...), also as serde writes
/// the enum (`robot_arm`). Missing or unknown (a newer studio's purpose): [DEFAULT_PURPOSE]
pub fn purpose_from_code(code: &str) -> Purpose {
    let code = code.trim();
    Purpose::from_id(code).or_else(|| Purpose::from_id(&code.replace('_', "-"))).unwrap_or(DEFAULT_PURPOSE)
}

/// `purpose` of `index.json` and of the `.json` of a build, as its id. Optional: the builds
/// published before it was recorded have none ([DEFAULT_PURPOSE])
mod purpose_code {
    use super::{DEFAULT_PURPOSE, Purpose, purpose_from_code};
    use serde::{Deserialize, Deserializer, Serializer};

    pub fn serialize<S: Serializer>(purpose: &Purpose, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(purpose.id())
    }

    pub fn deserialize<'de, D: Deserializer<'de>>(deserializer: D) -> Result<Purpose, D::Error> {
        Ok(Option::<String>::deserialize(deserializer)?.map_or(DEFAULT_PURPOSE, |code| purpose_from_code(&code)))
    }

    pub fn default() -> Purpose {
        DEFAULT_PURPOSE
    }
}

/// A build published (an entry of `index.json`, the `.json` the build script writes)
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct PrebuiltEntry {
    /// `<frame>-<board>-<version>[-beta|-dev]`: the name of its files
    pub name: String,
    pub frame: String,
    /// The board id of the studio
    pub board: String,
    pub version: String,
    pub channel: Channel,
    /// What the machine does ([DEFAULT_PURPOSE] for the builds that do not tell it)
    #[serde(default = "purpose_code::default", with = "purpose_code")]
    pub purpose: Purpose,
    /// The folder of its files in the published branch (`<channel>/<version>`)
    pub dir: String,
    #[serde(default)]
    pub target: String,
    #[serde(default)]
    pub branch: String,
    #[serde(default)]
    pub revision: String,
    #[serde(default)]
    pub commit: String,
    /// When it was built (UTC, ISO 8601)
    #[serde(default)]
    pub built: String,
    /// The size of the binary image
    #[serde(default)]
    pub size: u64,
    #[serde(default)]
    pub sha256: String,
}

impl PrebuiltEntry {
    /// The address of one of its files (`bin`, `elf`, `txt`) under `base` (ends with `/`)
    pub fn url(&self, base: &str, extension: &str) -> String {
        format!("{}{}/{}.{}", base, self.dir, self.name, extension)
    }

    /// The machine it is for: `<frame> · <board>`
    pub fn artifact(&self) -> String {
        format!("{}-{}", self.frame, self.board)
    }
}

/// `index.json` of the published builds
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct PrebuiltIndex {
    #[serde(default)]
    pub schema: u32,
    #[serde(default)]
    pub updated: String,
    #[serde(default)]
    pub builds: Vec<PrebuiltEntry>,
}

impl PrebuiltIndex {
    pub fn from_json(json: &str) -> Result<Self, serde_json::Error> {
        serde_json::from_str(json)
    }

    /// The builds that pass `filter`
    fn matching<'a, 'f>(&'a self, filter: &'f PrebuiltFilter) -> impl Iterator<Item = &'a PrebuiltEntry> + use<'a, 'f> {
        self.builds.iter().filter(move |b| filter.accepts(b))
    }

    /// The purposes of the builds of the channels `filter` accepts (whatever its purpose), in the
    /// order of [Purpose::ALL]
    pub fn purposes(&self, filter: &PrebuiltFilter) -> Vec<Purpose> {
        let filter = PrebuiltFilter { purpose: None, ..filter.clone() };
        let found: BTreeSet<Purpose> = self.matching(&filter).map(|b| b.purpose).collect();
        Purpose::ALL.into_iter().filter(|p| found.contains(p)).collect()
    }

    /// The versions published (of the builds `filter` accepts), newest first
    pub fn versions(&self, filter: &PrebuiltFilter) -> Vec<String> {
        let mut versions: Vec<String> = self.matching(filter).map(|b| b.version.clone()).collect::<BTreeSet<_>>().into_iter().collect();
        versions.sort_by(|a, b| compare_versions(b, a));
        versions
    }

    /// The channels published for a version (of the builds `filter` accepts)
    pub fn channels(&self, version: &str, filter: &PrebuiltFilter) -> Vec<Channel> {
        self.matching(filter).filter(|b| b.version == version).map(|b| b.channel).collect::<BTreeSet<_>>().into_iter().collect()
    }

    /// The builds of a version and channel (that `filter` accepts), by artifact (frame, board)
    pub fn builds(&self, version: &str, channel: Channel, filter: &PrebuiltFilter) -> Vec<&PrebuiltEntry> {
        let mut builds: Vec<&PrebuiltEntry> =
            self.matching(filter).filter(|b| b.version == version && b.channel == channel).collect();
        builds.sort_by_cached_key(|b| b.artifact());
        builds
    }

    pub fn find(&self, name: &str, channel: Channel, version: &str) -> Option<&PrebuiltEntry> {
        self.builds.iter().find(|b| b.name == name && b.channel == channel && b.version == version)
    }
}

/// Which builds are offered: the final ones always, the beta and development ones only when asked
/// (both off by default), and those of one purpose (any when `None`)
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PrebuiltFilter {
    pub beta: bool,
    pub dev: bool,
    pub purpose: Option<Purpose>,
}

impl PrebuiltFilter {
    pub fn accepts(&self, build: &PrebuiltEntry) -> bool {
        let channel = match build.channel {
            Channel::Final => true,
            Channel::Beta => self.beta,
            Channel::Dev => self.dev,
        };
        channel && self.purpose.is_none_or(|p| p == build.purpose)
    }
}

/// Compares two versions numerically by their dot separated parts (`0.0.10` > `0.0.9`); a part
/// that is not a number compares as text
pub fn compare_versions(a: &str, b: &str) -> Ordering {
    let parts = |v: &str| v.split(['.', '-']).map(|p| p.to_string()).collect::<Vec<_>>();
    let (a, b) = (parts(a), parts(b));
    for (x, y) in a.iter().zip(b.iter()) {
        let order = match (x.parse::<u64>(), y.parse::<u64>()) {
            (Ok(x), Ok(y)) => x.cmp(&y),
            _ => x.cmp(y),
        };
        if order != Ordering::Equal {
            return order;
        }
    }
    a.len().cmp(&b.len())
}

/// What a prebuilt firmware was built with: its `.txt`
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BuildInfo {
    pub frame: String,
    pub board: String,
    pub version: String,
    pub channel: Option<Channel>,
    /// What the machine does (`Purpose:`); `None` when the description does not tell it (the
    /// builds published before it was recorded: [DEFAULT_PURPOSE])
    pub purpose: Option<Purpose>,
    pub target: String,
    /// The cargo profile (`release-opt`...)
    pub profile: String,
    pub commit: String,
    pub revision: String,
    pub built: String,
    /// The `--features` list
    pub features: Vec<String>,
    /// The build-time parameters, `NAME` → value, as in the environment of the build
    pub params: BTreeMap<String, String>,
    /// The size of its binary image (`Size:`, bytes); `None` when the description does not tell it
    pub size: Option<u32>,
    /// The static RAM of the firmware (`Static RAM:`, bytes: `.data` and `.bss`), which its binary
    /// image does not tell; `None` in the builds published before it was recorded
    pub static_ram: Option<u32>,
    /// Where its code ends (`Code:`, bytes from the start of the image to the end of `.text`): the
    /// STM32G0B1 keeps the flash prefetch on only when it fits in the first flash bank
    /// ([crate::validate::flash_bank_issue]); `None` in the builds published before it was recorded
    pub code: Option<u32>,
}

#[derive(Clone, Debug, PartialEq, thiserror::Error)]
pub enum PrebuiltError {
    #[error("{0}")]
    Format(String),
    #[error("{0}")]
    Unsupported(String),
}

/// Reads the `.txt` of a build: `Key: value` lines, and the `Features:` and `Build-time
/// parameters:` sections with one item per indented line. Other keys and sections are ignored
pub fn parse_info(text: &str) -> Result<BuildInfo, PrebuiltError> {
    let mut info = BuildInfo::default();
    let mut section = "";
    for line in text.lines() {
        if line.trim().is_empty() {
            continue;
        }
        let indented = line.starts_with(' ') || line.starts_with('\t');
        let line_t = line.trim();
        if !indented {
            if let Some(name) = line_t.strip_suffix(':') {
                section = match name {
                    "Features" => "features",
                    "Build-time parameters" => "params",
                    _ => "other",
                };
                continue;
            }
            section = "";
            let Some((key, value)) = line_t.split_once(':') else { continue };
            let value = value.trim().to_string();
            match key.trim() {
                "Frame" => info.frame = value,
                "Board" => info.board = value,
                "Version" => info.version = value,
                "Channel" => info.channel = Channel::from_code(&value),
                "Purpose" => info.purpose = Some(purpose_from_code(&value)),
                "Target" => info.target = value,
                "Profile" => info.profile = value,
                "Commit" => info.commit = value,
                "Revision" => info.revision = value,
                "Built" => info.built = value,
                "Size" => info.size = value.split_whitespace().next().and_then(|n| n.parse().ok()),
                "Static RAM" => info.static_ram = value.split_whitespace().next().and_then(|n| n.parse().ok()),
                "Code" => info.code = value.split_whitespace().next().and_then(|n| n.parse().ok()),
                _ => {}
            }
            continue;
        }
        match section {
            // A feature printhor no longer has (it never changed the firmware): left out, so an older
            // build still loads (see `RETIRED_FEATURES`)
            "features" => info.features.extend(
                line_t.split(',').map(str::trim).filter(|f| !f.is_empty() && !crate::spec::RETIRED_FEATURES.contains(f)).map(String::from),
            ),
            "params" => {
                if let Some((key, value)) = line_t.split_once('=') {
                    info.params.insert(key.trim().to_string(), value.trim().to_string());
                }
            }
            _ => {}
        }
    }
    if info.board.is_empty() {
        return Err(PrebuiltError::Format(crate::t!("The build description names no board.")));
    }
    if info.features.is_empty() {
        return Err(PrebuiltError::Format(crate::t!("The build description lists no features.")));
    }
    Ok(info)
}

/// The configuration that builds a prebuilt firmware, and what could not be carried over
#[derive(Clone, Debug)]
pub struct Imported {
    pub spec: BuildSpec,
    /// Parameters of the build this catalog does not know (ignored)
    pub unknown_params: Vec<String>,
    /// Parameters whose value in the configuration is not the one of the build
    pub differing_params: Vec<String>,
    /// Whether the features of the configuration are not exactly those of the build
    pub features_differ: bool,
}

/// The configuration of the studio that builds the same firmware as a prebuilt one: its board, the
/// profile and purpose that its features match (the fewest features added or switched off), those
/// features, the cargo profile and its parameters as overrides (only those that differ from the
/// defaults of the build, as an imported configuration)
pub fn spec_from_info(catalog: &Catalog, info: &BuildInfo) -> Result<Imported, PrebuiltError> {
    let board = catalog.board(&info.board).ok_or_else(|| {
        PrebuiltError::Unsupported(crate::t!("The board `{board}` is not in the catalog of this studio.", board = info.board))
    })?;
    let requested: Vec<String> = info.features.iter().filter(|f| !AUTOMATIC_FEATURES.contains(&f.as_str())).cloned().collect();
    let wanted = features::resolve(&catalog.crates, FIRMWARE_CRATE, &info.features)
        .map_err(|e| PrebuiltError::Unsupported(crate::t!("The features of the build do not match this studio: {error}", error = e)))?;
    // The purpose the build declares; a build that does not tell it is an FDM printer
    let purpose = Some(info.purpose.unwrap_or(DEFAULT_PURPOSE));

    // The profile of the purpose first (the one the purpose step picks), then the others
    let mut profiles: Vec<&crate::catalog::Profile> = Vec::new();
    if let Some(purpose) = purpose {
        profiles.push(profile_for(catalog, board, purpose));
    }
    for p in &board.profiles {
        if !profiles.iter().any(|q| q.id == p.id) {
            profiles.push(p);
        }
    }
    let fine = !board.board_features.is_empty();
    let mut best: Option<(bool, usize, BuildSpec)> = None;
    for profile in profiles {
        let mut spec = BuildSpec::new(&board.id, &profile.id);
        if fine {
            let defaults = profile_features(catalog, board, profile);
            spec.extra_features = requested
                .iter()
                .filter(|f| !board.board_features.contains(f) && !defaults.contains(f))
                .cloned()
                .collect();
            spec.removed_features = defaults.iter().filter(|f| !requested.contains(f)).cloned().collect();
        } else {
            spec.extra_features = requested.iter().filter(|f| !profile.features.contains(f)).cloned().collect();
        }
        let Ok(resolved) = spec.resolve(catalog) else { continue };
        let same = resolved.features.of(FIRMWARE_CRATE) == wanted.of(FIRMWARE_CRATE);
        let changes = spec.extra_features.len() + spec.removed_features.len();
        let better = match &best {
            None => true,
            Some((best_same, best_changes, _)) => (same && !best_same) || (same == *best_same && changes < *best_changes),
        };
        if better {
            best = Some((same, changes, spec));
        }
    }
    let Some((same, _, mut spec)) = best else {
        return Err(PrebuiltError::Unsupported(crate::t!(
            "No profile of the board `{board}` builds these features.",
            board = info.board
        )));
    };
    spec.purpose = purpose;
    if let Some(profile) = CargoProfile::ALL.into_iter().find(|p| p.name() == info.profile) {
        spec.cargo_profile = profile;
    }

    // The parameters: scalars by name, vectors by `<NAME>_<AXIS>`
    let mut unknown_params = Vec::new();
    for (key, value) in &info.params {
        if key == "DEFMT_LOG" {
            spec.defmt_log = Some(value.clone());
            continue;
        }
        if let Some(param) = catalog.param(key)
            && matches!(param.kind, ParamKind::Scalar { .. })
        {
            spec.overrides.insert(key.clone(), ParamValue::Scalar(value.clone()));
            continue;
        }
        let vector = key.rsplit_once('_').and_then(|(name, axis)| {
            let axis = axis.to_ascii_lowercase();
            let param = catalog.param(name)?;
            (AXES.contains(&axis.as_str()) && matches!(param.kind, ParamKind::Vector { .. })).then(|| (name.to_string(), axis))
        });
        match vector {
            Some((name, axis)) => {
                if let ParamValue::Vector(values) =
                    spec.overrides.entry(name).or_insert_with(|| ParamValue::Vector(BTreeMap::new()))
                {
                    values.insert(axis, value.clone());
                }
            }
            None => unknown_params.push(key.clone()),
        }
    }
    spec.drop_default_overrides(catalog);

    // What the configuration builds with, against the build
    let env = spec.resolve(catalog).ok().and_then(|r| r.env().ok()).unwrap_or_default();
    let same_value = |a: &str, b: &str| match (parse_number(a), parse_number(b)) {
        (Some(a), Some(b)) => a == b,
        _ => a.trim() == b.trim(),
    };
    let differing_params = info
        .params
        .iter()
        .filter(|(k, _)| k.as_str() != "DEFMT_LOG" && !unknown_params.contains(k))
        .filter(|(k, v)| !env.get(*k).is_some_and(|e| same_value(e, v)))
        .map(|(k, _)| k.clone())
        .collect();
    Ok(Imported { spec, unknown_params, differing_params, features_differ: !same })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn real_catalog() -> Catalog {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../catalog/catalog.json");
        Catalog::from_json(&std::fs::read_to_string(path).expect("catalog.json")).expect("a valid catalog")
    }

    /// The description of a build, as `tools/cicd_build_firmware.sh` writes it
    const TXT: &str = "\
Printhor firmware: P3Steel-skr_mini_e3_v3-0.0.5-beta

Frame:       P3Steel
Board:       skr_mini_e3_v3
Version:     0.0.5
Channel:     beta
Target:      thumbv6m-none-eabi
Profile:     release-opt
Commit:      bb810f87567be38c3322b3a9e1dbe4c6920c00fe
Built:       2026-12-02T19:06:41Z
Size:        253268 bytes
Static RAM:  35872 bytes
Code:        201344 bytes

Features:
  skr_mini_e3_v3
  with-serial-usb
  with-serial-port-2
  float-point-f32-impl
  with-motion
  with-motion-stepper
  with-x-axis
  with-y-axis
  with-z-axis
  with-e-axis
  with-hot-end
  with-motion-chaining
  with-ps-on
  with-probe
  with-homing
  with-endstops
  with-hot-bed
  with-fan-layer
  marlin-compat
  with-print-job
  with-sd-card
  with-motion-cartessian-kinematics
  with-pressure-advance
  with-input-shaping
  with-trinamic
  with-eeprom
  with-spi
  sd-card-uses-spi

Build-time parameters:
  DEFAULT_MAX_ACCEL_PS_X=3000.0
  DEFAULT_MAX_ACCEL_PS_Z=500.0
  DEFAULT_WORLD_ORIGIN_WU_X=-18.2
  DEFAULT_WORLD_ORIGIN_WU_Z=-20
  DEFAULT_PROBE_OFFSET_FU_X=33.0
  TRINAMIC_RUN_CURRENT_MA_E=800
  MACHINE_TYPE=P3Steel
  INVERT_Y_DIR=true
  SEGMENT_QUEUE_SIZE=40
  NOT_A_PARAMETER=1

Command line:
  DEFAULT_MAX_ACCEL_PS_X=3000.0 cargo build ...
";

    #[test]
    fn parses_the_description() {
        let info = parse_info(TXT).unwrap();
        assert_eq!(info.frame, "P3Steel");
        assert_eq!(info.board, "skr_mini_e3_v3");
        assert_eq!(info.version, "0.0.5");
        assert_eq!(info.channel, Some(Channel::Beta));
        assert_eq!(info.profile, "release-opt");
        assert_eq!(info.features.len(), 28);
        assert_eq!(info.features[0], "skr_mini_e3_v3");
        assert_eq!(info.params.get("DEFAULT_WORLD_ORIGIN_WU_X").map(String::as_str), Some("-18.2"));
        assert_eq!(info.params.len(), 10);
        assert_eq!(info.size, Some(253268));
        assert_eq!(info.static_ram, Some(35872));
        // Published before it was recorded
        assert_eq!(parse_info(&TXT.replace("Static RAM:  35872 bytes\n", "")).unwrap().static_ram, None);
        assert_eq!(info.code, Some(201344));
        assert_eq!(parse_info(&TXT.replace("Code:        201344 bytes\n", "")).unwrap().code, None);
        assert!(parse_info("Frame: x\n").is_err());
    }

    #[test]
    fn rebuilds_the_configuration() {
        let catalog = real_catalog();
        let info = parse_info(TXT).unwrap();
        let imported = spec_from_info(&catalog, &info).unwrap();
        let spec = &imported.spec;
        assert_eq!(spec.board, "skr_mini_e3_v3");
        assert_eq!(spec.purpose, Some(Purpose::Fdm));
        assert!(!imported.features_differ, "{spec:?}");
        assert_eq!(imported.unknown_params, vec!["NOT_A_PARAMETER".to_string()]);
        assert!(imported.differing_params.is_empty(), "{:?}", imported.differing_params);
        // The same features and the same values as the build
        let r = spec.resolve(&catalog).unwrap();
        let wanted = features::resolve(&catalog.crates, FIRMWARE_CRATE, &info.features).unwrap();
        assert_eq!(r.features.of(FIRMWARE_CRATE), wanted.of(FIRMWARE_CRATE));
        let env = r.env().unwrap();
        assert_eq!(env.get("DEFAULT_WORLD_ORIGIN_WU_X").map(String::as_str), Some("-18.2"));
        assert_eq!(env.get("MACHINE_TYPE").map(String::as_str), Some("P3Steel"));
        assert_eq!(env.get("INVERT_Y_DIR").map(String::as_str), Some("true"));
        assert_eq!(env.get("TRINAMIC_RUN_CURRENT_MA_E").map(String::as_str), Some("800"));
    }

    /// A build published while printhor had `adc-is-async` (an FDM default then): it loads, the
    /// same configuration without it
    #[test]
    fn a_build_with_a_retired_feature_loads() {
        let catalog = real_catalog();
        let older = TXT.replace("  with-trinamic\n", "  with-trinamic\n  adc-is-async\n");
        assert_ne!(older, TXT);
        let info = parse_info(&older).unwrap();
        assert_eq!(info.features, parse_info(TXT).unwrap().features);
        let imported = spec_from_info(&catalog, &info).unwrap();
        assert!(!imported.features_differ && !imported.spec.extra_features.iter().any(|f| f == "adc-is-async"));
    }

    #[test]
    fn unknown_board() {
        let catalog = real_catalog();
        let mut info = parse_info(TXT).unwrap();
        info.board = "nope".into();
        assert!(spec_from_info(&catalog, &info).is_err());
    }

    #[test]
    fn the_index() {
        let entry = |name: &str, version: &str, channel: Channel| PrebuiltEntry {
            name: name.into(),
            frame: "P3Steel".into(),
            board: "skr_mini_e3_v3".into(),
            version: version.into(),
            channel,
            purpose: Purpose::Fdm,
            dir: format!("{}/{}", channel.code(), version),
            target: String::new(),
            branch: String::new(),
            revision: String::new(),
            commit: String::new(),
            built: String::new(),
            size: 0,
            sha256: String::new(),
        };
        let index = PrebuiltIndex {
            schema: 1,
            updated: String::new(),
            builds: vec![
                entry("a-0.0.9", "0.0.9", Channel::Final),
                entry("a-0.0.10-beta", "0.0.10", Channel::Beta),
                entry("a-0.0.10-dev", "0.0.10", Channel::Dev),
            ],
        };
        let all = PrebuiltFilter { beta: true, dev: true, purpose: None };
        assert_eq!(index.versions(&all), vec!["0.0.10", "0.0.9"]);
        assert_eq!(index.channels("0.0.10", &all), vec![Channel::Beta, Channel::Dev]);
        assert_eq!(index.builds("0.0.9", Channel::Final, &all).len(), 1);
        // By default only the final builds
        let default = PrebuiltFilter::default();
        assert_eq!(index.versions(&default), vec!["0.0.9"]);
        assert!(index.channels("0.0.10", &default).is_empty());
        let beta = PrebuiltFilter { beta: true, ..PrebuiltFilter::default() };
        assert_eq!(index.channels("0.0.10", &beta), vec![Channel::Beta]);
        assert_eq!(
            index.builds[1].url(PUBLISH_BASE_URL, "elf"),
            "https://raw.githubusercontent.com/cbruiz/printhor/firmware-builds/beta/0.0.10/a-0.0.10-beta.elf"
        );
        let json = r#"{"schema":1,"builds":[{"name":"n","frame":"f","board":"b","version":"1.0","channel":"dev","dir":"dev/1.0","size":3}]}"#;
        assert_eq!(PrebuiltIndex::from_json(json).unwrap().builds[0].channel, Channel::Dev);
    }

    /// The builds published before the purpose was recorded are FDM printers; the newer ones tell it
    #[test]
    fn the_purpose_of_a_build() {
        let json = r#"{"schema":1,"builds":[
            {"name":"old","frame":"f","board":"b","version":"1.0","channel":"final","dir":"final/1.0"},
            {"name":"laser","frame":"f","board":"b","version":"1.1","channel":"final","dir":"final/1.1","purpose":"laser"},
            {"name":"arm","frame":"f","board":"b","version":"1.1","channel":"dev","dir":"dev/1.1","purpose":"robot-arm"},
            {"name":"arm2","frame":"f","board":"b","version":"1.1","channel":"beta","dir":"beta/1.1","purpose":"robot_arm"},
            {"name":"null","frame":"f","board":"b","version":"1.1","channel":"final","dir":"final/1.1","purpose":null},
            {"name":"new","frame":"f","board":"b","version":"1.1","channel":"final","dir":"final/1.1","purpose":"plotter"}
        ]}"#;
        let index = PrebuiltIndex::from_json(json).unwrap();
        let purposes: Vec<Purpose> = index.builds.iter().map(|b| b.purpose).collect();
        assert_eq!(
            purposes,
            vec![Purpose::Fdm, Purpose::Laser, Purpose::RobotArm, Purpose::RobotArm, Purpose::Fdm, Purpose::Fdm]
        );
        // Written back as its id
        let entry = serde_json::to_value(&index.builds[2]).unwrap();
        assert_eq!(entry["purpose"], "robot-arm");

        // The purposes offered follow the channels shown
        assert_eq!(index.purposes(&PrebuiltFilter::default()), vec![Purpose::Fdm, Purpose::Laser]);
        let all = PrebuiltFilter { beta: true, dev: true, purpose: None };
        assert_eq!(index.purposes(&all), vec![Purpose::Fdm, Purpose::Laser, Purpose::RobotArm]);
        let laser = PrebuiltFilter { purpose: Some(Purpose::Laser), ..PrebuiltFilter::default() };
        assert_eq!(index.versions(&laser), vec!["1.1"]);
        assert_eq!(index.builds("1.1", Channel::Final, &laser).len(), 1);
        let fdm = PrebuiltFilter { purpose: Some(Purpose::Fdm), ..PrebuiltFilter::default() };
        assert_eq!(index.versions(&fdm), vec!["1.1", "1.0"]);

        // The description: `Purpose:` when it tells it, FDM otherwise
        assert_eq!(parse_info(TXT).unwrap().purpose, None);
        let laser_txt = TXT.replace("Channel:     beta\n", "Channel:     beta\nPurpose:     laser\n");
        assert_eq!(parse_info(&laser_txt).unwrap().purpose, Some(Purpose::Laser));
    }
}
