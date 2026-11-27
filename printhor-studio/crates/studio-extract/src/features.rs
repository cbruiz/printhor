//! Cargo features: the user-facing features of the firmware (with the comment above each one as its
//! description) and the feature tables of the crates taking part in the resolution.

use std::collections::BTreeMap;
use std::path::Path;

use studio_core::catalog::{CrateFeatures, Feature, FIRMWARE_CRATE};
use toml_edit::DocumentMut;

use crate::heuristics::feature_group;
use crate::ExtractError;

/// A parsed `Cargo.toml`: the package name, its feature table (in declaration order, with the
/// comment above each feature) and its optional dependencies
#[derive(Debug, Default)]
pub struct Manifest {
    pub package: String,
    pub version: String,
    /// (name, entries, comment above)
    pub features: Vec<(String, Vec<String>, String)>,
    /// The entries marked `# default` of each feature (recommended defaults, the rest mandatory)
    pub defaults: BTreeMap<String, Vec<String>>,
    pub optional_deps: Vec<String>,
}

impl Manifest {
    pub fn read(path: &Path) -> Result<Self, ExtractError> {
        let text = std::fs::read_to_string(path).map_err(|e| ExtractError::io(path, e))?;
        Self::parse(&text).map_err(|e| ExtractError::Manifest { path: path.display().to_string(), message: e })
    }

    pub fn parse(text: &str) -> Result<Self, String> {
        let doc: DocumentMut = text.parse().map_err(|e: toml_edit::TomlError| e.to_string())?;
        let mut manifest = Manifest::default();
        if let Some(package) = doc.get("package").and_then(|p| p.as_table_like()) {
            manifest.package = package.get("name").and_then(|v| v.as_str()).unwrap_or_default().to_string();
            manifest.version = package.get("version").and_then(|v| v.as_str()).unwrap_or_default().to_string();
        }
        if let Some(features) = doc.get("features").and_then(|f| f.as_table()) {
            for (name, item) in features.iter() {
                let entries = item
                    .as_array()
                    .map(|a| a.iter().filter_map(|v| v.as_str().map(str::to_string)).collect())
                    .unwrap_or_default();
                let comment = features
                    .key(name)
                    .and_then(|k| k.leaf_decor().prefix())
                    .and_then(|p| p.as_str())
                    .map(comment_above)
                    .unwrap_or_default();
                if let Some(array) = item.as_array() {
                    let marked = default_entries(array);
                    if !marked.is_empty() {
                        manifest.defaults.insert(name.to_string(), marked);
                    }
                }
                manifest.features.push((name.to_string(), entries, comment));
            }
        }
        // Optional dependencies: [dependencies] and [target.'cfg(..)'.dependencies]
        let mut tables = Vec::new();
        if let Some(deps) = doc.get("dependencies").and_then(|d| d.as_table_like()) {
            tables.push(deps);
        }
        if let Some(targets) = doc.get("target").and_then(|t| t.as_table_like()) {
            for (_, target) in targets.iter() {
                if let Some(deps) = target.get("dependencies").and_then(|d| d.as_table_like()) {
                    tables.push(deps);
                }
            }
        }
        for deps in tables {
            for (name, spec) in deps.iter() {
                let optional = spec
                    .as_table_like()
                    .and_then(|t| t.get("optional"))
                    .and_then(|o| o.as_bool())
                    .unwrap_or(false);
                if optional && !manifest.optional_deps.iter().any(|d| d == name) {
                    manifest.optional_deps.push(name.to_string());
                }
            }
        }
        manifest.optional_deps.sort();
        Ok(manifest)
    }

    pub fn crate_features(&self) -> CrateFeatures {
        CrateFeatures {
            features: self.features.iter().map(|(n, e, _)| (n.clone(), e.clone())).collect(),
            optional_deps: self.optional_deps.clone(),
            defaults: self.defaults.clone(),
        }
    }
}

/// The marker of a recommended default entry, a comment right after it on its line
pub const DEFAULT_MARKER: &str = "# default";

/// The entries of an array marked as recommended defaults: `"with-arcs", # default`. The comment
/// after an entry is part of the decor before the next one (or the trailing decor of the array
/// after the last one): its first line is what follows the entry on its own line
fn default_entries(array: &toml_edit::Array) -> Vec<String> {
    let values: Vec<&toml_edit::Value> = array.iter().collect();
    let mut out = Vec::new();
    for (i, value) in values.iter().enumerate() {
        let Some(name) = value.as_str() else { continue };
        let after = match values.get(i + 1) {
            Some(next) => next.decor().prefix().and_then(|p| p.as_str()).unwrap_or_default().to_string(),
            None => {
                let suffix = value.decor().suffix().and_then(|p| p.as_str()).unwrap_or_default();
                format!("{suffix}{}", array.trailing().as_str().unwrap_or_default())
            }
        };
        let line = after.split('\n').next().unwrap_or_default();
        if line.trim_start().starts_with(DEFAULT_MARKER) {
            out.push(name.to_string());
        }
    }
    out
}

/// The comment block right above a key: the contiguous `#` lines before it (a blank line ends the
/// block), without the `#`, the banners (`#####`, `#|||> BOARDS`) nor commented-out entries
fn comment_above(prefix: &str) -> String {
    let mut lines: Vec<&str> = prefix.split('\n').collect();
    // The last fragment is the indentation before the key
    if lines.last().is_some_and(|l| l.trim().is_empty()) {
        lines.pop();
    }
    let mut block = Vec::new();
    for line in lines.iter().rev() {
        let trimmed = line.trim();
        if !trimmed.starts_with('#') {
            break;
        }
        block.push(trimmed);
    }
    block.reverse();
    let cleaned: Vec<String> = block
        .iter()
        .map(|l| l.trim_start_matches('#').trim().to_string())
        .filter(|l| {
            !l.is_empty()
                && l.chars().any(|c| c.is_ascii_alphanumeric())
                && !l.starts_with('|')
                // A commented-out entry: `"with-foo",` or `with-foo = [...]`
                && !l.starts_with('"')
                && !l.contains(" = [")
        })
        .collect();
    cleaned.join(" ")
}

/// The user-facing features of the firmware, in declaration order. `default` is left out (builds
/// use `--no-default-features`)
pub fn firmware_features(firmware: &Manifest, board_features: &[String]) -> Vec<Feature> {
    let names: Vec<&str> = firmware.features.iter().map(|(n, _, _)| n.as_str()).collect();
    let mut features: Vec<Feature> = firmware
        .features
        .iter()
        .filter(|(name, _, _)| name != "default")
        .map(|(name, _, comment)| Feature {
            name: name.clone(),
            description: comment.clone(),
            group: feature_group(name, board_features),
            conflicts: Vec::new(),
        })
        .collect();

    // Mutually exclusive: the arcs with the I/J axes (its comment). The numeric precisions are not:
    // printhor-hwa-common compiles the highest one enabled (fixed point 128 > f64 > f32), so a
    // profile's f32 can be raised by adding another one
    let mut conflicts: Vec<(String, String)> = Vec::new();
    if names.contains(&"with-arcs") {
        for axis in ["with-i-axis", "with-j-axis"] {
            if names.contains(&axis) {
                conflicts.push(("with-arcs".into(), axis.into()));
                conflicts.push((axis.into(), "with-arcs".into()));
            }
        }
    }
    for feature in &mut features {
        feature.conflicts = conflicts.iter().filter(|(a, _)| *a == feature.name).map(|(_, b)| b.clone()).collect();
    }
    features
}

/// The feature tables of the firmware (keyed [FIRMWARE_CRATE]) and of the other manifests
pub fn crate_tables(firmware: &Manifest, others: &[Manifest]) -> BTreeMap<String, CrateFeatures> {
    let mut crates = BTreeMap::new();
    crates.insert(FIRMWARE_CRATE.to_string(), firmware.crate_features());
    for manifest in others {
        crates.insert(manifest.package.clone(), manifest.crate_features());
    }
    crates
}

#[cfg(test)]
mod tests {

    #[test]
    fn recommended_defaults_are_marked() {
        let m = Manifest::parse(
            "[package]\nname = \"printhor\"\n[features]\nboard_x = [\n    \"hw\",\n    \"with-arcs\", # default\n    \"with-a-axis\", \"with-b-axis\",\n    \"with-spi\", # default: the SD card\n    \"float-point-f32-impl\", # default\n]\nplain = [\"a\", \"b\"]\n",
        )
        .unwrap();
        assert_eq!(m.defaults.get("board_x").unwrap(), &vec!["with-arcs".to_string(), "with-spi".into(), "float-point-f32-impl".into()]);
        assert!(!m.defaults.contains_key("plain"));
        assert_eq!(m.crate_features().features["board_x"].len(), 6);
    }

    use super::*;
    use studio_core::catalog::FeatureGroup;

    const CARGO: &str = r#"
[package]
name = "prinThor"
version = "0.0.5"

[features]
default = ["native"]

# Highly convenient
# for development
native = ["dep:board"]

# Hardware device features

with-defmt = ["defmt"]
####################
#||||> BOARDS ######
####################

# A board
#"with-foo",
board_a = ["board/a", "board?/b", "with-defmt"]
float-point-f32-impl = []
fixed-point-128-impl = []
with-arcs = []
with-i-axis = []

[dependencies]
defmt = { version = "1", optional = true }
board = { version = "0.1", optional = true, default-features = false }
plain = "1"

[target.'cfg(target_os = "none")'.dependencies]
cortex-m-rt = { version = "0.7", optional = true }
"#;

    #[test]
    fn parses_features_comments_and_optional_deps() {
        let m = Manifest::parse(CARGO).unwrap();
        assert_eq!(m.package, "prinThor");
        assert_eq!(m.version, "0.0.5");
        assert_eq!(m.optional_deps, ["board", "cortex-m-rt", "defmt"]);
        let get = |n: &str| m.features.iter().find(|(name, _, _)| name == n).unwrap();
        assert_eq!(get("native").2, "Highly convenient for development");
        assert_eq!(get("with-defmt").2, "", "a blank line ends the block");
        assert_eq!(get("board_a").2, "A board");
        assert_eq!(get("board_a").1, ["board/a", "board?/b", "with-defmt"]);
    }

    #[test]
    fn firmware_features_have_groups_and_conflicts() {
        let m = Manifest::parse(CARGO).unwrap();
        let features = firmware_features(&m, &["board_a".to_string()]);
        assert!(features.iter().all(|f| f.name != "default"));
        let get = |n: &str| features.iter().find(|f| f.name == n).unwrap();
        assert_eq!(get("board_a").group, FeatureGroup::Board);
        assert!(get("float-point-f32-impl").conflicts.is_empty(), "the precisions are ordered, not exclusive");
        assert_eq!(get("with-arcs").conflicts, ["with-i-axis"]);
        assert_eq!(get("with-i-axis").conflicts, ["with-arcs"]);
        let tables = crate_tables(&m, &[]);
        assert!(tables.contains_key(FIRMWARE_CRATE));
        assert!(tables[FIRMWARE_CRATE].features.contains_key("default"));
    }
}
