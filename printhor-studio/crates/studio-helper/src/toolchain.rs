//! The Rust toolchain the checkout selects (its `rust-toolchain.toml` applies, since the probes run
//! from the firmware directory): its version and its installed targets. The one of the sandbox, or
//! the one of the system (`rustc` in `PATH`).

use std::path::{Path, PathBuf};
use std::process::Command;

use studio_extract::cargo;

use crate::sandbox::Sandbox;

#[derive(Clone, Debug, Default)]
pub struct Toolchain {
    /// `rustc -V`
    pub rustc: Option<String>,
    pub sysroot: Option<PathBuf>,
}

impl Toolchain {
    /// Probes the toolchain from `dir` (the `printhor/` directory of the checkout). In the sandbox
    /// it never installs anything (that is [Sandbox::ensure_toolchain]'s job)
    pub fn probe(dir: &Path, sandbox: Option<&Sandbox>) -> Self {
        let rustc = |args: &[&str]| {
            let mut command = Command::new(sandbox.map(|s| s.bin("rustc")).unwrap_or_else(|| PathBuf::from("rustc")));
            command.current_dir(dir).args(args);
            for var in cargo::inherited_vars() {
                command.env_remove(var);
            }
            if let Some(sandbox) = sandbox {
                command.envs(sandbox.env_vars()).env("RUSTUP_AUTO_INSTALL", "0");
            }
            command
                .output()
                .ok()
                .filter(|o| o.status.success())
                .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
                .filter(|s| !s.is_empty())
        };
        Toolchain { rustc: rustc(&["-V"]), sysroot: rustc(&["--print", "sysroot"]).map(PathBuf::from) }
    }

    /// The targets with a standard library installed (`<sysroot>/lib/rustlib/<triple>/lib`)
    pub fn targets(&self) -> Vec<String> {
        let Some(sysroot) = &self.sysroot else { return Vec::new() };
        let Ok(entries) = std::fs::read_dir(sysroot.join("lib").join("rustlib")) else { return Vec::new() };
        let mut targets: Vec<String> = entries
            .filter_map(Result::ok)
            .filter(|e| e.path().join("lib").is_dir())
            .filter_map(|e| e.file_name().into_string().ok())
            .collect();
        targets.sort();
        targets
    }

    pub fn has_target(&self, triple: &str) -> bool {
        self.sysroot.as_ref().is_some_and(|s| s.join("lib").join("rustlib").join(triple).join("lib").is_dir())
    }
}
