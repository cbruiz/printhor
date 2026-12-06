//! probe-rs, run by the helper to flash a board through a debug probe (ST-Link, CMSIS-DAP, J-Link)
//! wired to its SWD header: `probe-rs download --verify --chip <chip>` writes the ELF where it is
//! linked (after the bootloader of the board, if any: the erase only takes the sectors written),
//! then `probe-rs reset` starts it.
//!
//! The one in `PATH`, else the one `cargo install probe-rs-tools` puts in `~/.cargo/bin` (or
//! `$CARGO_HOME/bin`). The helper does not download it: it would need a checksum pinned per
//! release and platform, as picotool has.

use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::Duration;

use studio_core::t;

use crate::sandbox::{Log, run_logged_for};

/// Erasing, writing and verifying a few hundred KB takes some seconds; a slow probe, a minute
const DOWNLOAD_TIMEOUT: Duration = Duration::from_secs(240);
const RESET_TIMEOUT: Duration = Duration::from_secs(30);

/// How to install probe-rs, when it is not found
pub fn install_hint() -> String {
    t!("probe-rs is not installed: install it with `cargo install probe-rs-tools --locked` (or the installer of \
     probe.rs), then try again. The helper finds it in PATH or in ~/.cargo/bin.")
}

#[derive(Clone, Debug)]
pub struct ProbeRs {
    program: PathBuf,
}

impl ProbeRs {
    /// The probe-rs of `PATH`, else the one of the cargo home of the user
    pub fn find() -> Option<Self> {
        let name = format!("probe-rs{}", std::env::consts::EXE_SUFFIX);
        let candidates = std::iter::once(PathBuf::from(&name)).chain(cargo_bin().map(|dir| dir.join(&name)));
        candidates.map(|program| ProbeRs { program }).find(|p| p.version().is_some())
    }

    pub fn program(&self) -> &Path {
        &self.program
    }

    fn command(&self, args: &[&str]) -> Command {
        let mut command = Command::new(&self.program);
        command.args(args).stdin(Stdio::null());
        command
    }

    /// `probe-rs --version` (`probe-rs 0.31.0 (git commit: 3de1cae)`), when it runs
    pub fn version(&self) -> Option<String> {
        let output = self.command(&["--version"]).stderr(Stdio::null()).output().ok()?;
        if !output.status.success() {
            return None;
        }
        String::from_utf8_lossy(&output.stdout).lines().map(str::trim).find(|l| !l.is_empty()).map(str::to_string)
    }

    /// Writes, verifies and starts a firmware: its ELF, or a raw binary at `bin_base` (a published
    /// build)
    pub fn download(&self, chip: &str, image: &Path, bin_base: Option<u32>, log: &Log) -> Result<(), String> {
        // What probe-rs said, to explain a failure (the error is its exit status)
        let said = std::sync::Arc::new(std::sync::Mutex::new(String::new()));
        let log: Log = {
            let (log, said) = (log.clone(), said.clone());
            std::sync::Arc::new(move |line: &str| {
                let mut said = said.lock().unwrap_or_else(|e| e.into_inner());
                said.push_str(line);
                said.push(' ');
                log(line);
            })
        };
        let fail = |e: String| explain(&format!("{e}: {}", said.lock().unwrap_or_else(|e| e.into_inner())));
        let path = image.to_string_lossy();
        let base = bin_base.map(|base| format!("{base:#010x}"));
        let mut args = vec!["download", "--verify", "--chip", chip];
        if let Some(base) = &base {
            args.extend(["--binary-format", "bin", "--base-address", base]);
        }
        args.push(&path);
        log(&format!("$ probe-rs {}", args.join(" ")));
        run_logged_for(self.command(&args), &log, Some(DOWNLOAD_TIMEOUT)).map_err(fail)?;
        log(&format!("$ probe-rs reset --chip {chip}"));
        run_logged_for(self.command(&["reset", "--chip", chip]), &log, Some(RESET_TIMEOUT)).map_err(fail)
    }
}

/// The bin directory of the cargo home (`$CARGO_HOME/bin`, else `~/.cargo/bin`)
fn cargo_bin() -> Option<PathBuf> {
    let home = std::env::var_os("CARGO_HOME").map(PathBuf::from).or_else(|| {
        std::env::var_os(if cfg!(windows) { "USERPROFILE" } else { "HOME" }).map(|h| PathBuf::from(h).join(".cargo"))
    })?;
    Some(home.join("bin"))
}

/// A failure of probe-rs, with what to check when it is the usual one
fn explain(error: &str) -> String {
    let lower = error.to_lowercase();
    if lower.contains("no probe") || lower.contains("probe was found") || lower.contains("no connected probes") {
        t!("No debug probe found: plug the probe (ST-Link, CMSIS-DAP, J-Link) into the computer and its SWD wires into the board, \
         and power the board.")
    } else {
        error.to_string()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn explains_a_missing_probe() {
        assert!(explain("Error: No connected probes were found.").contains("SWD"));
        assert_eq!(explain("exit status 1"), "exit status 1");
    }
}
