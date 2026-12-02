//! What this build of the app is: its version, channel and, when built by the CI, the git revision
//! and the date (`STUDIO_GIT_REV`, `STUDIO_BUILD_DATE` at build time). Shown in the footer, so that a
//! report says which app was used (the hosted one changes with every deploy).

use crate::storage;

pub const APP_VERSION: &str = env!("CARGO_PKG_VERSION");

fn non_empty(value: Option<&'static str>) -> Option<&'static str> {
    value.map(str::trim).filter(|v| !v.is_empty())
}

/// The short git revision the app was built from (CI builds)
pub fn git_rev() -> Option<&'static str> {
    non_empty(option_env!("STUDIO_GIT_REV"))
}

/// The day the app was built, `YYYY-MM-DD` (CI builds)
pub fn build_date() -> Option<&'static str> {
    non_empty(option_env!("STUDIO_BUILD_DATE"))
}

/// One line: `Printhor Studio 0.1.0 · beta · 1a2b3c4d · 2026-12-01` (the parts known)
pub fn line() -> String {
    let mut parts = vec![format!("Printhor Studio {APP_VERSION}")];
    if storage::is_beta() {
        parts.push("beta".into());
    }
    parts.extend(git_rev().map(String::from));
    parts.extend(build_date().map(String::from));
    parts.join(" \u{b7} ")
}
