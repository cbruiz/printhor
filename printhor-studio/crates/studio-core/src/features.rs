//! Cargo feature resolution across the crates of the catalog (the firmware, `printhor-hwa-common`
//! and the board crates), as cargo does it for a `--no-default-features --features ...` build.
//!
//! Entries of a feature list:
//! - `name`: a feature of the same crate, or the implicit feature of an optional dependency
//! - `dep:name`: enables the optional dependency `name`
//! - `crate/feature`: enables the dependency `crate` (if optional) and its feature
//! - `crate?/feature`: enables the feature only if the dependency is enabled by something else
//!
//! Crates without a feature table in the catalog (embassy, ...) are not tracked. The tracked
//! dependencies are all declared with `default-features = false` in printhor, so default
//! features are not applied either.

use std::collections::{BTreeMap, BTreeSet};

use crate::catalog::CrateFeatures;

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ResolvedFeatures {
    /// Enabled features, by crate
    per_crate: BTreeMap<String, BTreeSet<String>>,
    /// Enabled optional dependencies
    enabled_optional: BTreeSet<String>,
    /// Every optional dependency of a tracked crate
    optional: BTreeSet<String>,
}

static EMPTY: BTreeSet<String> = BTreeSet::new();

impl ResolvedFeatures {
    /// The enabled features of a crate (empty if none or not tracked)
    pub fn of(&self, krate: &str) -> &BTreeSet<String> {
        self.per_crate.get(krate).unwrap_or(&EMPTY)
    }

    pub fn has(&self, krate: &str, feature: &str) -> bool {
        self.of(krate).contains(feature)
    }

    /// Whether a crate is part of the build: optional dependencies only when enabled, the rest
    /// (the root and the regular dependencies) always
    pub fn is_crate_enabled(&self, krate: &str) -> bool {
        !self.optional.contains(krate) || self.enabled_optional.contains(krate)
    }
}

#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
pub enum FeatureError {
    #[error("crate `{0}` is not in the catalog")]
    UnknownCrate(String),
    #[error("`{krate}` has no feature `{feature}`")]
    UnknownFeature { krate: String, feature: String },
}

/// Resolves the features requested on the command line for `root`
pub fn resolve(
    crates: &BTreeMap<String, CrateFeatures>,
    root: &str,
    requested: &[String],
) -> Result<ResolvedFeatures, FeatureError> {
    let root_table = crates.get(root).ok_or_else(|| FeatureError::UnknownCrate(root.to_string()))?;
    for feature in requested {
        if !root_table.features.contains_key(feature) && !root_table.optional_deps.contains(feature) {
            return Err(FeatureError::UnknownFeature { krate: root.to_string(), feature: feature.clone() });
        }
    }

    let mut resolved = ResolvedFeatures {
        optional: crates.values().flat_map(|t| t.optional_deps.iter().cloned()).collect(),
        ..Default::default()
    };
    // Weak dependency features (`crate?/feature`), applied once the crate is enabled
    let mut weak: BTreeSet<(String, String)> = BTreeSet::new();
    let mut queue: Vec<(String, String)> = requested.iter().map(|f| (root.to_string(), f.clone())).collect();

    loop {
        while let Some((krate, entry)) = queue.pop() {
            enable(crates, &mut resolved, &mut weak, &mut queue, &krate, &entry);
        }
        let ready: Vec<(String, String)> = weak
            .iter()
            .filter(|(dep, feature)| resolved.is_crate_enabled(dep) && !resolved.has(dep, feature))
            .cloned()
            .collect();
        if ready.is_empty() {
            break;
        }
        for (dep, feature) in ready {
            weak.remove(&(dep.clone(), feature.clone()));
            queue.push((dep, feature));
        }
    }
    Ok(resolved)
}

fn enable(
    crates: &BTreeMap<String, CrateFeatures>,
    resolved: &mut ResolvedFeatures,
    weak: &mut BTreeSet<(String, String)>,
    queue: &mut Vec<(String, String)>,
    krate: &str,
    entry: &str,
) {
    let Some(table) = crates.get(krate) else {
        // Not tracked (an external crate): nothing to resolve
        return;
    };
    if let Some(dep) = entry.strip_prefix("dep:") {
        resolved.enabled_optional.insert(dep.to_string());
        return;
    }
    if let Some((dep, feature)) = entry.split_once('/') {
        if let Some(dep) = dep.strip_suffix('?') {
            weak.insert((dep.to_string(), feature.to_string()));
        } else {
            if table.optional_deps.iter().any(|d| d == dep) {
                resolved.enabled_optional.insert(dep.to_string());
            }
            queue.push((dep.to_string(), feature.to_string()));
        }
        return;
    }
    if let Some(entries) = table.features.get(entry) {
        if resolved.per_crate.entry(krate.to_string()).or_default().insert(entry.to_string()) {
            queue.extend(entries.iter().map(|e| (krate.to_string(), e.clone())));
        }
    } else if table.optional_deps.iter().any(|d| d == entry) {
        // The implicit feature of an optional dependency
        resolved.per_crate.entry(krate.to_string()).or_default().insert(entry.to_string());
        resolved.enabled_optional.insert(entry.to_string());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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

    /// A reduced printhor: the firmware, the common HAL and two boards
    fn crates() -> BTreeMap<String, CrateFeatures> {
        let mut crates = BTreeMap::new();
        crates.insert(
            "printhor".to_string(),
            table(
                &[
                    ("with-motion", &["printhor-hwa-common/with-motion", "board-a?/with-motion", "board-b?/with-motion"]),
                    ("with-x-axis", &["board-a?/with-x-axis", "board-b?/with-x-axis"]),
                    ("cartessian", &["with-motion", "with-x-axis"]),
                    ("board_a", &["cartessian", "board-a", "board-a/chip-1"]),
                    ("board_b", &["dep:board-b", "board-b/chip-2"]),
                    ("with-defmt", &["dep:defmt", "board-a?/with-defmt"]),
                ],
                &["board-a", "board-b", "defmt"],
            ),
        );
        crates.insert(
            "printhor-hwa-common".to_string(),
            table(&[("with-motion", &["embedded-hal-0"]), ("with-x-axis", &[])], &["embedded-hal-0"]),
        );
        for board in ["board-a", "board-b"] {
            crates.insert(
                board.to_string(),
                table(
                    &[
                        ("with-motion", &["printhor-hwa-common/with-motion"]),
                        ("with-x-axis", &["printhor-hwa-common/with-x-axis"]),
                        ("with-defmt", &["embassy-stm32/defmt"]),
                        ("chip-1", &["embassy-stm32/stm32g0b1re"]),
                        ("chip-2", &[]),
                    ],
                    &[],
                ),
            );
        }
        crates
    }

    fn features(list: &[&str]) -> Vec<String> {
        list.iter().map(|s| s.to_string()).collect()
    }

    #[test]
    fn resolves_a_profile_across_crates() {
        let r = resolve(&crates(), "printhor", &features(&["board_a"])).unwrap();
        assert_eq!(
            r.of("printhor").iter().map(String::as_str).collect::<Vec<_>>(),
            ["board-a", "board_a", "cartessian", "with-motion", "with-x-axis"]
        );
        // Weak features reach the enabled board only
        assert!(r.has("board-a", "with-motion") && r.has("board-a", "with-x-axis") && r.has("board-a", "chip-1"));
        assert!(r.of("board-b").is_empty());
        assert!(r.is_crate_enabled("board-a") && !r.is_crate_enabled("board-b"));
        // Regular (non optional) dependencies are always part of the build
        assert!(r.is_crate_enabled("printhor-hwa-common"));
        assert!(r.has("printhor-hwa-common", "with-motion") && r.has("printhor-hwa-common", "with-x-axis"));
        assert!(r.is_crate_enabled("embedded-hal-0"));
    }

    #[test]
    fn weak_features_apply_when_the_crate_is_enabled_later() {
        // `with-defmt` comes first, the board (which enables `board-a`) after it
        let r = resolve(&crates(), "printhor", &features(&["with-defmt", "board_a"])).unwrap();
        assert!(r.has("board-a", "with-defmt"));
        assert!(r.is_crate_enabled("defmt"));
        let r = resolve(&crates(), "printhor", &features(&["with-defmt", "board_b"])).unwrap();
        assert!(!r.has("board-a", "with-defmt"));
        assert!(r.is_crate_enabled("board-b") && r.has("board-b", "chip-2"));
    }

    #[test]
    fn unknown_features_and_crates_are_errors() {
        assert_eq!(
            resolve(&crates(), "printhor", &features(&["nope"])),
            Err(FeatureError::UnknownFeature { krate: "printhor".into(), feature: "nope".into() })
        );
        assert_eq!(resolve(&crates(), "nope", &[]), Err(FeatureError::UnknownCrate("nope".into())));
    }

    #[test]
    fn nothing_requested_resolves_to_nothing() {
        let r = resolve(&crates(), "printhor", &[]).unwrap();
        assert!(r.of("printhor").is_empty());
        assert!(!r.is_crate_enabled("board-a"));
    }
}
