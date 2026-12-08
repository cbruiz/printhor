//! Builds the Printhor Studio [Catalog] from a printhor checkout:
//!
//! - the firmware features (`printhor/Cargo.toml`, with the comment above each one) and the
//!   feature tables of `printhor-hwa-common` and the board crates ([features]);
//! - the build-time parameters of the sources, with their `cfg` context ([params]);
//! - the `[env]` of the checkout's `.cargo/config.toml` files (the defaults of a build there);
//! - the curated `catalog/boards.toml` and `catalog/params.toml` ([curated]);
//! - lint warnings: env names differing from their constant, files not reached, drift between the
//!   curated data and the sources.
//!
//! Used by the `studio-extract` CLI (writes `catalog/catalog.json`) and by the local helper (serves
//! the catalog of the checkout it builds).

pub mod cargo;
pub mod curated;
pub mod features;
pub mod glossary;
pub mod heuristics;
pub mod params;

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

use studio_core::catalog::{
    Board, CATALOG_SCHEMA, Catalog, FIRMWARE_CRATE, FeatureGroup, Param, ParamKind, ParamValue, SourceInfo,
};

use crate::curated::ParamOverride;
use crate::features::Manifest;
use crate::params::{Found, Walker};

/// The board crates of `hwi-boards/` taking part in the catalog (boilerplate and esp32 are not
/// dependencies of the firmware)
pub const BOARD_CRATES: [&str; 5] = [
    "printhor-hwi_native",
    "printhor-hwi_skr_mini_e3",
    "printhor-hwi_mks_robin_nano",
    "printhor-hwi_nucleo_64_arduino_cnc_hat",
    "printhor-hwi_rp_2040",
];

/// The root file of the firmware binary, relative to the checkout
const FIRMWARE_ROOT: &str = "printhor/src/bin/printhor.rs";

#[derive(Debug, thiserror::Error)]
pub enum ExtractError {
    #[error("{path}: {source}")]
    Io { path: String, source: std::io::Error },
    #[error("{path}: invalid manifest: {message}")]
    Manifest { path: String, message: String },
    #[error("{path}: invalid curated data: {message}")]
    Curated { path: String, message: String },
    #[error("{0} is not a printhor checkout (printhor/, printhor-hwa-common/ and hwi-boards/ expected)")]
    NotACheckout(String),
}

impl ExtractError {
    pub(crate) fn io(path: &Path, source: std::io::Error) -> Self {
        ExtractError::Io { path: path.display().to_string(), source }
    }
}

#[derive(Clone, Debug)]
pub struct Options {
    /// The printhor checkout
    pub printhor_dir: PathBuf,
    /// The directory of `boards.toml` and `params.toml`
    pub curated_dir: PathBuf,
}

impl Options {
    /// The checkout, and the curated data of the studio in it (or of this build of the studio)
    pub fn for_checkout(printhor_dir: &Path) -> Self {
        let in_checkout = printhor_dir.join("printhor-studio").join("catalog");
        let curated_dir = if in_checkout.join("boards.toml").is_file() { in_checkout } else { studio_catalog_dir() };
        Self { printhor_dir: printhor_dir.to_path_buf(), curated_dir }
    }
}

/// `printhor-studio/catalog` of this build
pub fn studio_catalog_dir() -> PathBuf {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("..").join("..").join("catalog");
    dir.canonicalize().unwrap_or(dir)
}

pub fn is_checkout(dir: &Path) -> bool {
    dir.join("printhor").join("Cargo.toml").is_file()
        && dir.join("printhor-hwa-common").join("Cargo.toml").is_file()
        && dir.join("hwi-boards").is_dir()
}

/// The checkout enclosing the studio: the one of this build, else the first ancestor of the
/// current directory that is a checkout
pub fn default_printhor_dir() -> Option<PathBuf> {
    let built_in = Path::new(env!("CARGO_MANIFEST_DIR")).join("..").join("..").join("..");
    if is_checkout(&built_in) {
        return built_in.canonicalize().ok();
    }
    let cwd = std::env::current_dir().ok()?;
    cwd.ancestors().find(|d| is_checkout(d)).map(Path::to_path_buf)
}

pub fn extract(options: &Options) -> Result<Catalog, ExtractError> {
    let checkout = options.printhor_dir.as_path();
    if !is_checkout(checkout) {
        return Err(ExtractError::NotACheckout(checkout.display().to_string()));
    }
    let mut warnings = Vec::new();

    let firmware = Manifest::read(&checkout.join("printhor").join("Cargo.toml"))?;
    let hwa_common = Manifest::read(&checkout.join("printhor-hwa-common").join("Cargo.toml"))?;
    let mut board_manifests = Vec::new();
    for dir in BOARD_CRATES {
        let path = checkout.join("hwi-boards").join(dir).join("Cargo.toml");
        if path.is_file() {
            board_manifests.push((dir, Manifest::read(&path)?));
        } else {
            warnings.push(format!("hwi-boards/{dir}: board crate not found"));
        }
    }

    let boards = curated::read_boards(&options.curated_dir.join("boards.toml"))?;
    let overrides = curated::read_params(&options.curated_dir.join("params.toml"))?;

    // Features
    let board_features: Vec<String> =
        boards.iter().flat_map(|b| b.profiles.iter().flat_map(|p| p.features.iter().cloned())).collect();
    let features = features::firmware_features(&firmware, &board_features);
    let mut others = vec![hwa_common];
    others.extend(board_manifests.iter().map(|(_, m)| Manifest {
        package: m.package.clone(),
        version: m.version.clone(),
        features: m.features.clone(),
        optional_deps: m.optional_deps.clone(),
        defaults: m.defaults.clone(),
    }));
    let crates = features::crate_tables(&firmware, &others);

    // Parameters
    let mut walker = Walker::new(checkout);
    walker.walk_crate(FIRMWARE_CRATE, &checkout.join(FIRMWARE_ROOT));
    walker.walk_crate("printhor-hwa-common", &checkout.join("printhor-hwa-common").join("src").join("lib.rs"));
    for (dir, manifest) in &board_manifests {
        walker.walk_crate(&manifest.package, &checkout.join("hwi-boards").join(dir).join("src").join("lib.rs"));
    }
    warnings.append(&mut walker.warnings);
    warnings.extend(unreached_files(checkout, &walker.visited, &board_manifests));
    let config_env = config_env(checkout, &mut warnings);
    let params = assemble_params(std::mem::take(&mut walker.found), &overrides, &config_env, &mut warnings);

    let mut catalog = Catalog {
        schema: CATALOG_SCHEMA,
        source: source_info(checkout, &firmware.version),
        boards,
        features,
        crates,
        params,
        warnings: Vec::new(),
        peripherals: Vec::new(),
    };
    // The glossary: the resources each board takes, from its board code
    for board in &catalog.boards {
        let Some(source) = &board.board_source else {
            warnings.push(format!("board {}: no board_source in boards.toml (no glossary)", board.id));
            continue;
        };
        // The sources of the board crate and of hwa-common: their constructors and type aliases
        let crate_dir = checkout.join(source).ancestors().find(|d| d.join("Cargo.toml").is_file()).map(Path::to_path_buf);
        let mut crates: Vec<String> = Vec::new();
        for dir in crate_dir.iter().map(|d| d.join("src")).chain(std::iter::once(checkout.join("printhor-hwa-common/src"))) {
            rust_sources(&dir, &mut crates);
        }
        match std::fs::read_to_string(checkout.join(source)) {
            Ok(text) => match glossary::scan_with(&board.id, &text, &crates) {
                Ok(uses) => catalog.peripherals.extend(uses),
                Err(e) => warnings.push(format!("board {}: {source}: {e}", board.id)),
            },
            Err(e) => warnings.push(format!("board {}: {source}: {e}", board.id)),
        }
    }
    validate_boards(&catalog, &mut warnings);
    validate_board_identity(checkout, &catalog, &mut warnings);
    validate_overrides(&catalog, &overrides, &mut warnings);
    warnings.sort();
    warnings.dedup();
    catalog.warnings = warnings;
    Ok(catalog)
}

/// The catalog without what changes on every commit or edit of the checkout (the git revision and
/// the dirty flag), to compare a regenerated catalog with a stored one
pub fn normalized_for_check(catalog: &Catalog) -> Catalog {
    let mut c = catalog.clone();
    c.source.git_rev = None;
    c.source.dirty = false;
    c
}

fn assemble_params(
    found: Vec<Found>,
    overrides: &BTreeMap<String, ParamOverride>,
    config_env: &BTreeMap<String, String>,
    warnings: &mut Vec<String>,
) -> Vec<Param> {
    let mut by_name: BTreeMap<String, Vec<Found>> = BTreeMap::new();
    for f in found {
        by_name.entry(f.name.clone()).or_default().push(f);
    }
    by_name
        .into_iter()
        .map(|(name, mut defs)| {
            defs.sort_by(|a, b| {
                (&a.definition.krate, &a.definition.file, a.definition.line)
                    .cmp(&(&b.definition.krate, &b.definition.file, b.definition.line))
            });
            let kind: ParamKind = defs[0].kind.clone();
            for d in &defs[1..] {
                if d.kind != kind {
                    warnings.push(format!(
                        "{}:{}: {} defined as {:?} here and {:?} in {}:{}",
                        d.definition.file, d.definition.line, name, d.kind, kind, defs[0].definition.file,
                        defs[0].definition.line
                    ));
                }
            }
            let o = overrides.get(&name).cloned().unwrap_or_default();
            Param {
                group: o.group.unwrap_or_else(|| heuristics::param_group(&name)),
                label: o.label.unwrap_or_else(|| heuristics::param_label(&name)),
                unit: o.unit.or_else(|| heuristics::param_unit(&name).map(str::to_string)),
                advanced: o.advanced.unwrap_or_else(|| heuristics::param_advanced(&name)),
                help: o.help,
                min: o.min,
                max: o.max,
                config_default: if matches!(kind, ParamKind::Scalar { .. }) { config_env.get(&name).cloned() } else { None },
                footprint: o.footprint.unwrap_or(false),
                inherits: o.inherits,
                kind,
                definitions: defs.into_iter().map(|f| f.definition).collect(),
                name,
            }
        })
        .collect()
}

/// `[env]` of the root `.cargo/config.toml` and of `printhor/.cargo/config.toml` (the firmware is
/// built from `printhor/`, so its config is the nearer one and wins)
fn config_env(checkout: &Path, warnings: &mut Vec<String>) -> BTreeMap<String, String> {
    let mut env = BTreeMap::new();
    for path in [checkout.join(".cargo").join("config.toml"), checkout.join("printhor").join(".cargo").join("config.toml")] {
        let Ok(text) = std::fs::read_to_string(&path) else { continue };
        let table: toml::Table = match toml::from_str(&text) {
            Ok(t) => t,
            Err(e) => {
                warnings.push(format!("{}: not parsed: {e}", path.strip_prefix(checkout).unwrap_or(&path).display()));
                continue;
            }
        };
        let Some(entries) = table.get("env").and_then(|e| e.as_table()) else { continue };
        for (key, value) in entries {
            let value = match value {
                toml::Value::String(s) => Some(s.clone()),
                toml::Value::Table(t) => t.get("value").and_then(|v| v.as_str()).map(str::to_string),
                other => Some(other.to_string()),
            };
            if let Some(value) = value {
                env.insert(key.clone(), value);
            }
        }
    }
    env
}

/// Source files mentioning a build-time parameter that the walk did not reach from a crate root
fn unreached_files(checkout: &Path, visited: &BTreeSet<PathBuf>, boards: &[(&str, Manifest)]) -> Vec<String> {
    let mut dirs = vec![checkout.join("printhor").join("src"), checkout.join("printhor-hwa-common").join("src")];
    dirs.extend(boards.iter().map(|(dir, _)| checkout.join("hwi-boards").join(dir).join("src")));
    let mut files = Vec::new();
    for dir in dirs {
        rust_files(&dir, &mut files);
    }
    let mut warnings = Vec::new();
    for file in files {
        if visited.contains(&file) {
            continue;
        }
        let Ok(text) = std::fs::read_to_string(&file) else { continue };
        let mentions = text.lines().any(|l| {
            let l = l.trim_start();
            l.starts_with("#[const_env::env_item(") || (l.contains("make_") && l.contains("env = \""))
        });
        if mentions {
            let rel = file.strip_prefix(checkout).unwrap_or(&file).display().to_string();
            warnings.push(format!("{rel}: not reached from its crate root: its build-time parameters are left out"));
        }
    }
    warnings
}

fn rust_files(dir: &Path, out: &mut Vec<PathBuf>) {
    let Ok(entries) = std::fs::read_dir(dir) else { return };
    let mut entries: Vec<PathBuf> = entries.flatten().map(|e| e.path()).collect();
    entries.sort();
    for path in entries {
        if path.is_dir() {
            if path.file_name().is_some_and(|n| n != "target") {
                rust_files(&path, out);
            }
        } else if path.extension().is_some_and(|e| e == "rs") {
            out.push(path);
        }
    }
}

/// The version and the git state of a checkout (what [Catalog::source] says, without extracting)
pub fn checkout_source(checkout: &Path) -> Result<SourceInfo, ExtractError> {
    let firmware = Manifest::read(&checkout.join("printhor").join("Cargo.toml"))?;
    Ok(source_info(checkout, &firmware.version))
}

fn source_info(checkout: &Path, version: &str) -> SourceInfo {
    let git = |args: &[&str]| {
        std::process::Command::new("git")
            .arg("-C")
            .arg(checkout)
            .args(args)
            .output()
            .ok()
            .filter(|o| o.status.success())
            .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
    };
    SourceInfo {
        version: version.to_string(),
        git_rev: git(&["rev-parse", "HEAD"]).filter(|r| !r.is_empty()),
        // Changes to the firmware sources only: the studio (its code, the catalog it writes) does not
        // make the firmware "modified"
        dirty: git(&["status", "--porcelain", "--untracked-files=no", "--", ".", ":(exclude)printhor-studio"]).is_some_and(|s| !s.is_empty()),
    }
}

/// The curated identity of each board (`machine_board`, `usb`) against its crate sources: the
/// `MACHINE_BOARD` string and the VID/PID of its USB device must be there
fn validate_board_identity(checkout: &Path, catalog: &Catalog, warnings: &mut Vec<String>) {
    for board in &catalog.boards {
        if board.machine_board.is_none() && board.usb.is_none() {
            continue;
        }
        let mut files = Vec::new();
        rust_files(&checkout.join("hwi-boards").join(&board.crate_name).join("src"), &mut files);
        let sources: Vec<String> = files.iter().filter_map(|f| std::fs::read_to_string(f).ok()).collect();
        if let Some(name) = &board.machine_board {
            let quoted = format!("\"{name}\"");
            let found = sources.iter().flat_map(|s| s.lines()).any(|l| l.contains("MACHINE_BOARD") && l.contains(&quoted));
            if !found {
                warnings.push(format!("boards.toml: {}: no `MACHINE_BOARD` {quoted} in {}", board.id, board.crate_name));
            }
        }
        if let Some(usb) = &board.usb {
            let config = format!("Config::new(0x{:04x}, 0x{:04x})", usb.vendor_id, usb.product_id);
            if !sources.iter().any(|s| s.contains(&config)) {
                warnings.push(format!("boards.toml: {}: no USB device `{config}` in {}", board.id, board.crate_name));
            }
            if usb.reset_interface && !sources.iter().any(|s| s.contains("RESET_REQUEST_BOOTSEL")) {
                warnings.push(format!("boards.toml: {}: no USB reset interface in {}", board.id, board.crate_name));
            }
        }
    }
}

fn validate_boards(catalog: &Catalog, warnings: &mut Vec<String>) {
    let firmware = &catalog.crates[FIRMWARE_CRATE];
    let mut profile_ids = BTreeSet::new();
    let mut covered = BTreeSet::new();
    for board in &catalog.boards {
        if !catalog.crates.contains_key(&board.crate_name) {
            warnings.push(format!("boards.toml: {}: unknown crate {}", board.id, board.crate_name));
        }
        for profile in &board.profiles {
            if !profile_ids.insert(profile.id.clone()) {
                warnings.push(format!("boards.toml: duplicated profile id {}", profile.id));
            }
            let unknown: Vec<&String> = profile.features.iter().filter(|f| !firmware.features.contains_key(*f)).collect();
            if !unknown.is_empty() {
                warnings.push(format!("boards.toml: {}/{}: unknown features {:?}", board.id, profile.id, unknown));
                continue;
            }
            match studio_core::features::resolve(&catalog.crates, FIRMWARE_CRATE, &profile.features) {
                Ok(resolved) => {
                    if !resolved.is_crate_enabled(&board.crate_name) {
                        warnings.push(format!(
                            "boards.toml: {}/{}: the profile does not enable {}",
                            board.id, profile.id, board.crate_name
                        ));
                    }
                    covered.extend(resolved.of(FIRMWARE_CRATE).iter().cloned());
                }
                Err(e) => warnings.push(format!("boards.toml: {}/{}: {e}", board.id, profile.id)),
            }
        }
    }
    // Drift: firmware features selecting a board crate that no curated profile covers
    let board_crates: Vec<&str> = catalog.boards.iter().map(|b| b.crate_name.as_str()).chain(BOARD_CRATES).collect();
    for feature in &catalog.features {
        if feature.group == FeatureGroup::Development || covered.contains(&feature.name) {
            continue;
        }
        let entries = &firmware.features[&feature.name];
        let selects = entries.iter().any(|e| {
            let target = e.strip_prefix("dep:").unwrap_or(e);
            let target = target.split_once('/').map(|(c, _)| c).unwrap_or(target);
            !target.ends_with('?') && board_crates.contains(&target)
        });
        if selects {
            warnings.push(format!(
                "boards.toml: feature `{}` selects a board crate but no curated profile covers it",
                feature.name
            ));
        }
    }
}

fn validate_overrides(catalog: &Catalog, overrides: &BTreeMap<String, ParamOverride>, warnings: &mut Vec<String>) {
    for name in overrides.keys() {
        if catalog.param(name).is_none() {
            warnings.push(format!("params.toml: {name}: no such parameter in the sources"));
        }
    }
    for param in &catalog.params {
        if param.min.is_none() && param.max.is_none() {
            continue;
        }
        let mut values: Vec<(String, String)> = Vec::new();
        for d in &param.definitions {
            match &d.default {
                ParamValue::Scalar(v) => values.push((format!("{}:{}", d.file, d.line), v.clone())),
                ParamValue::Vector(map) => {
                    values.extend(map.iter().map(|(axis, v)| (format!("{}:{} ({axis})", d.file, d.line), v.clone())))
                }
            }
        }
        if let Some(v) = &param.config_default {
            values.push((".cargo/config.toml [env]".into(), v.clone()));
        }
        for (place, value) in values {
            let Ok(number) = value.parse::<f64>() else { continue };
            // Not set: the value of the parameter it inherits
            if param.inherits.is_some() && number < 0.0 {
                continue;
            }
            let below = param.min.is_some_and(|m| number < m);
            let above = param.max.is_some_and(|m| number > m);
            if below || above {
                warnings.push(format!(
                    "params.toml: {}: default {value} at {place} is out of the curated range [{:?}, {:?}]",
                    param.name, param.min, param.max
                ));
            }
        }
    }
}

/// The boards of a catalog as `(id, label)`, for the CLI summary
pub fn board_summary(boards: &[Board]) -> Vec<(String, String)> {
    boards.iter().map(|b| (b.id.clone(), b.label.clone())).collect()
}

/// The text of the Rust sources under a directory
fn rust_sources(dir: &Path, out: &mut Vec<String>) {
    let Ok(entries) = std::fs::read_dir(dir) else { return };
    let mut paths: Vec<PathBuf> = entries.filter_map(|e| e.ok().map(|e| e.path())).collect();
    paths.sort();
    for path in paths {
        if path.is_dir() {
            rust_sources(&path, out);
        } else if path.extension().is_some_and(|e| e == "rs")
            && let Ok(text) = std::fs::read_to_string(&path)
        {
            out.push(text);
        }
    }
}
