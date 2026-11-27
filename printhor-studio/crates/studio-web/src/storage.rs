//! The workspace kept in the browser: the configuration being edited and the saved ones
//! (`localStorage`: small JSON documents). Every access tolerates a storage that is missing or
//! refuses (private windows): the app then works without persistence.

use std::collections::BTreeMap;
use studio_core::BuildSpec;

const CURRENT: &str = "printhor-studio.current";
const SAVED: &str = "printhor-studio.saved";

fn local() -> Option<web_sys::Storage> {
    web_sys::window()?.local_storage().ok()?
}

fn get(key: &str) -> Option<String> {
    local()?.get_item(key).ok()?
}

fn set(key: &str, value: &str) {
    if let Some(storage) = local() {
        let _ = storage.set_item(key, value);
    }
}

fn remove(key: &str) {
    if let Some(storage) = local() {
        let _ = storage.remove_item(key);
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
