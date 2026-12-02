//! Running cargo on the checkout, shared by `studio-footprint` and the local helper: the
//! environment a nested build must not inherit, and the one-line reason of a failed build.

/// Variables that `cargo run` and rustup set for the running tool and that must not reach a
/// nested build of the firmware (they would select another toolchain, target or target directory)
pub const INHERITED: &[&str] =
    &["RUSTUP_TOOLCHAIN", "CARGO", "CARGO_TARGET_DIR", "CARGO_BUILD_TARGET", "RUSTFLAGS", "CARGO_ENCODED_RUSTFLAGS"];

/// Whether a variable of this process must be removed from a nested cargo build
pub fn is_inherited(key: &str) -> bool {
    INHERITED.contains(&key)
        || ["CARGO_PKG_", "CARGO_MANIFEST_", "CARGO_BIN_", "CARGO_CRATE_"].iter().any(|p| key.starts_with(p))
}

/// The variables of this process to remove from a nested cargo build
pub fn inherited_vars() -> Vec<String> {
    let mut vars: Vec<String> = INHERITED.iter().map(|v| v.to_string()).collect();
    vars.extend(std::env::vars_os().filter_map(|(k, _)| k.into_string().ok()).filter(|k| is_inherited(k)));
    vars.sort();
    vars.dedup();
    vars
}

/// The reason of a failed build, from cargo's error output: a linker overflow says it best
/// ("does not fit: section '.text' will not fit in region 'FLASH': overflowed by N bytes"), else
/// the first error that is not cargo's summary
pub fn failure_summary(stderr: &str) -> Option<String> {
    if let Some(line) =
        stderr.lines().map(str::trim).find(|l| l.contains("overflowed by") || l.contains("will not fit in region"))
    {
        let line = line.trim_start_matches("= note:").trim();
        return Some(format!("does not fit: {}", line.chars().take(200).collect::<String>()));
    }
    let errors: Vec<&str> = stderr.lines().map(str::trim).filter(|l| l.starts_with("error")).collect();
    errors
        .iter()
        .find(|l| !l.starts_with("error: could not compile") && !l.starts_with("error: aborting"))
        .or(errors.first())
        .map(|l| l.chars().take(240).collect::<String>())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn summaries() {
        let overflow = "   Compiling printhor\n  = note: rust-lld: error: section '.text' will not fit in region 'FLASH': overflowed by 3000 bytes\nerror: could not compile `printhor`";
        assert_eq!(
            failure_summary(overflow).unwrap(),
            "does not fit: rust-lld: error: section '.text' will not fit in region 'FLASH': overflowed by 3000 bytes"
        );
        let compile = "error: could not compile `x`\nerror[E0425]: cannot find value `y`\nerror: aborting";
        assert_eq!(failure_summary(compile).unwrap(), "error[E0425]: cannot find value `y`");
        assert_eq!(failure_summary("error: could not compile `x`").unwrap(), "error: could not compile `x`");
        assert_eq!(failure_summary("   Compiling x\n"), None);
        assert!(is_inherited("CARGO_PKG_NAME") && is_inherited("RUSTUP_TOOLCHAIN") && !is_inherited("PATH"));
    }
}
