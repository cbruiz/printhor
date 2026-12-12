//! The workspace kept in the browser: the configuration being edited and the saved ones
//! (`localStorage`: small JSON documents). Every access tolerates a storage that is missing or
//! refuses (private windows): the app then works without persistence.

use std::borrow::Cow;
use std::collections::BTreeMap;
use studio_core::BuildSpec;

/// The release channel of this build: `STUDIO_CHANNEL=beta` at build time (the beta published in
/// `/printhor/studio/beta/`), else the stable app
pub fn is_beta() -> bool {
    matches!(option_env!("STUDIO_CHANNEL"), Some("beta"))
}

/// The browser key of a setting. The beta shares its origin, so its `localStorage`, with the stable
/// app: its keys get a prefix of their own, so a change of format in the beta never reaches the
/// stable workspace (and the stable keys stay as they always were)
pub fn key(name: &'static str) -> Cow<'static, str> {
    if is_beta() { Cow::Owned(format!("beta.{name}")) } else { Cow::Borrowed(name) }
}

const CURRENT: &str = "printhor-studio.current";
const SAVED: &str = "printhor-studio.saved";

fn local() -> Option<web_sys::Storage> {
    web_sys::window()?.local_storage().ok()?
}

fn get(name: &'static str) -> Option<String> {
    local()?.get_item(&key(name)).ok()?
}

fn set(name: &'static str, value: &str) {
    if let Some(storage) = local() {
        let _ = storage.set_item(&key(name), value);
    }
}

fn remove(name: &'static str) {
    if let Some(storage) = local() {
        let _ = storage.remove_item(&key(name));
    }
}

pub fn load_current() -> Option<BuildSpec> {
    BuildSpec::from_json(&get(CURRENT)?).ok()
}

pub fn store_current(spec: Option<&BuildSpec>) {
    match spec {
        Some(spec) => set(CURRENT, &spec.to_json()),
        None => remove(CURRENT),
    }
}

/// Saved configurations, by name
pub fn load_saved() -> BTreeMap<String, BuildSpec> {
    get(SAVED).and_then(|json| serde_json::from_str(&json).ok()).unwrap_or_default()
}

pub fn store_saved(saved: &BTreeMap<String, BuildSpec>) {
    if let Ok(json) = serde_json::to_string(saved) {
        set(SAVED, &json);
    }
}

const LANG: &str = "printhor-studio.lang";
const ADVANCED: &str = "printhor-studio.advanced";

/// The language picked by the user (`None`: the browser's)
pub fn load_lang() -> Option<studio_core::i18n::Lang> {
    get(LANG).and_then(|code| studio_core::i18n::Lang::from_code(&code))
}

pub fn store_lang(lang: studio_core::i18n::Lang) {
    set(LANG, lang.code());
}

pub fn load_advanced() -> bool {
    get(ADVANCED).as_deref() == Some("1")
}

pub fn store_advanced(on: bool) {
    set(ADVANCED, if on { "1" } else { "0" });
}

const HELPER: &str = "printhor-studio.helper";

#[derive(serde::Serialize, serde::Deserialize, Default)]
struct HelperSettings {
    address: String,
    token: String,
}

/// The address and the token of the local helper (empty when never connected)
pub fn load_helper() -> (String, String) {
    let settings: HelperSettings = get(HELPER).and_then(|json| serde_json::from_str(&json).ok()).unwrap_or_default();
    (settings.address, settings.token)
}

pub fn store_helper(address: &str, token: &str) {
    if token.is_empty() {
        remove(HELPER);
    } else if let Ok(json) = serde_json::to_string(&HelperSettings { address: address.into(), token: token.into() }) {
        set(HELPER, &json);
    }
}

const VERIFY_DONE: &str = "printhor-studio.verify-done";

/// The sections of Verify and adjust marked done, by machine (the name of its configuration)
pub fn load_verify_done(machine: &str) -> std::collections::BTreeSet<String> {
    let all: BTreeMap<String, std::collections::BTreeSet<String>> =
        get(VERIFY_DONE).and_then(|json| serde_json::from_str(&json).ok()).unwrap_or_default();
    all.get(machine).cloned().unwrap_or_default()
}

pub fn store_verify_done(machine: &str, done: &std::collections::BTreeSet<String>) {
    let mut all: BTreeMap<String, std::collections::BTreeSet<String>> =
        get(VERIFY_DONE).and_then(|json| serde_json::from_str(&json).ok()).unwrap_or_default();
    if done.is_empty() {
        all.remove(machine);
    } else {
        all.insert(machine.to_string(), done.clone());
    }
    if let Ok(json) = serde_json::to_string(&all) {
        set(VERIFY_DONE, &json);
    }
}

const PRINT_TESTS: &str = "printhor-studio.print-tests";

/// The settings of the calibration tests of a machine: the common ones and those of each test changed
/// from its defaults (by the id of the test)
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, Default, PartialEq)]
pub struct PrintTests {
    pub common: Option<studio_core::print_tests::Common>,
    pub setups: BTreeMap<String, studio_core::print_tests::TestSetup>,
    /// The tests the user marked done (by id)
    #[serde(default)]
    pub done: std::collections::BTreeSet<String>,
    /// The settings of the laser focus test, changed from its defaults (`with-laser-or-spindle`)
    #[serde(default)]
    pub laser: Option<studio_core::laser_tests::LaserSetup>,
    /// The settings of the laser power test, changed from its defaults
    #[serde(default)]
    pub laser_power: Option<studio_core::laser_tests::LaserPowerSetup>,
    /// The settings of the laser cut test on a print, changed from its defaults (a 3D printer with
    /// a laser)
    #[serde(default)]
    pub print_cut: Option<studio_core::print_cut::CutSetup>,
}

/// The settings of the calibration tests, by machine (the name of its configuration)
pub fn load_print_tests(machine: &str) -> PrintTests {
    let all: BTreeMap<String, PrintTests> = get(PRINT_TESTS).and_then(|json| serde_json::from_str(&json).ok()).unwrap_or_default();
    all.get(machine).cloned().unwrap_or_default()
}

pub fn store_print_tests(machine: &str, tests: &PrintTests) {
    let mut all: BTreeMap<String, PrintTests> = get(PRINT_TESTS).and_then(|json| serde_json::from_str(&json).ok()).unwrap_or_default();
    all.insert(machine.to_string(), tests.clone());
    if let Ok(json) = serde_json::to_string(&all) {
        set(PRINT_TESTS, &json);
    }
}

const BED_SCREWS: &str = "printhor-studio.bed-screws";

/// The leveling screws of the bed of a machine (the name of its configuration): their thread, the
/// way their knobs turn and where they are
pub fn load_bed_screws(machine: &str) -> studio_core::verify::BedScrews {
    let all: BTreeMap<String, studio_core::verify::BedScrews> = get(BED_SCREWS).and_then(|json| serde_json::from_str(&json).ok()).unwrap_or_default();
    all.get(machine).cloned().unwrap_or_default()
}

pub fn store_bed_screws(machine: &str, screws: &studio_core::verify::BedScrews) {
    let mut all: BTreeMap<String, studio_core::verify::BedScrews> = get(BED_SCREWS).and_then(|json| serde_json::from_str(&json).ok()).unwrap_or_default();
    all.insert(machine.to_string(), screws.clone());
    if let Ok(json) = serde_json::to_string(&all) {
        set(BED_SCREWS, &json);
    }
}

const SYNCED: &str = "printhor-studio.synced";

/// What the last build and the board have of a configuration: the fingerprints
/// (`BuildSpec::fingerprint`) of the configuration last built and of the one last flashed; empty
/// when unknown (never built, a firmware of another origin)
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, Default, PartialEq)]
pub struct Synced {
    pub built: String,
    pub flashed: String,
}

/// [Synced] by configuration (its name; empty for one not saved yet)
pub fn load_synced() -> BTreeMap<String, Synced> {
    get(SYNCED).and_then(|json| serde_json::from_str(&json).ok()).unwrap_or_default()
}

pub fn store_synced(synced: &BTreeMap<String, Synced>) {
    if let Ok(json) = serde_json::to_string(synced) {
        set(SYNCED, &json);
    }
}

const PREBUILT_URL: &str = "printhor-studio.prebuilt-url";

/// Where the prebuilt firmwares are read from (ends with `/`): the `firmware-builds` branch of the
/// repository, or another address kept under `printhor-studio.prebuilt-url` (a fork, a local
/// server to try a publication)
pub fn prebuilt_base_url() -> String {
    match get(PREBUILT_URL).map(|u| u.trim().to_string()).filter(|u| !u.is_empty()) {
        Some(url) if url.ends_with('/') => url,
        Some(url) => format!("{url}/"),
        None => studio_core::prebuilt::PUBLISH_BASE_URL.to_string(),
    }
}
