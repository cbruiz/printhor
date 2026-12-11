//! The protocol of the local build helper (`studio-helper`, phase 4): a small native server on
//! `127.0.0.1` that builds the firmware with the user's Rust toolchain. The helper and the web app
//! share these types, so both sides stay in step.
//!
//! Every request carries the helper's token in the [TOKEN_HEADER] header. The endpoints:
//!
//! | Method and path | Body / answer |
//! |-----------------|---------------|
//! | `GET /api/health` | [Health] |
//! | `GET /api/catalog` | the [crate::Catalog] of the helper's checkout |
//! | `POST /api/builds` | a [crate::BuildSpec] → `202` [BuildStatus] (`409` when a build runs) |
//! | `GET /api/builds/{id}` | [BuildStatus] |
//! | `GET /api/builds/{id}/log?from=N` | server-sent events: `line` (one log line), `status` ([BuildStatus], first and last) |
//! | `GET /api/builds/{id}/elf` | the firmware ELF of a successful build |
//! | `DELETE /api/builds/{id}` | cancels a running build, or forgets a finished one → [BuildStatus] |
//! | `POST /api/picotool/load?board=<id>` | a firmware ELF (`application/octet-stream`) → [PicotoolRun]: reboots a running printhor into BOOTSEL, writes, verifies and starts it (`409` while another picotool runs) |
//! | `POST /api/picotool/reboot?board=<id>` | → [PicotoolRun]: reboots a running printhor into BOOTSEL |
//! | `POST /api/probe-rs/download?board=<id>` | a firmware ELF → [PicotoolRun]: writes it through a debug probe (SWD) with probe-rs, verifies it and starts the board (`409` while another board operation runs) |
//! | `GET /api/probe-rs/progress` | [ProbeProgress]: the step of the probe-rs flashing running, and how far it is |
//! | `GET /api/sandbox` | the disk space of the sandbox → [SandboxUsage] (`404` without a sandbox) |
//! | `DELETE /api/sandbox/{part}` | empties a [SandboxPart] (`409` while building or installing) → [SandboxUsage] |
//!
//! Errors answer with an [ApiError] body.

use serde::{Deserialize, Serialize};

use crate::catalog::SourceInfo;

/// Bumped on incompatible changes of the protocol
pub const API_VERSION: u32 = 1;

pub const DEFAULT_PORT: u16 = 7878;

/// The address the PWA is published at (GitHub Pages: the stable app in `/printhor/studio/`, the
/// beta in `/printhor/studio/beta/`, both of this origin)
pub const HOSTED_ORIGIN: &str = "https://cbruiz.github.io";

/// The browser origins the helper allows without `--allow-origin`: the development server
/// (`trunk serve`) and the hosted PWA. The token is required from every one of them
pub const DEFAULT_ORIGINS: [&str; 3] = ["http://127.0.0.1:8080", "http://localhost:8080", HOSTED_ORIGIN];

/// The header carrying the token (a custom header also forces a CORS preflight)
pub const TOKEN_HEADER: &str = "x-printhor-studio-token";

/// The `DEFMT_LOG` levels the helper accepts
pub const DEFMT_LEVELS: [&str; 6] = ["off", "error", "warn", "info", "debug", "trace"];

/// What the helper and its checkout offer
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct Health {
    pub api: u32,
    /// Version of the helper
    pub helper: String,
    /// The printhor checkout it builds
    pub checkout: String,
    pub source: SourceInfo,
    /// `rustc -V` of the toolchain the checkout selects, `None` without one
    pub rustc: Option<String>,
    /// The installed targets of that toolchain
    pub targets: Vec<String>,
    /// The build running now
    pub current: Option<BuildStatus>,
    /// The system C/C++ compiler and linker (the one tool installed system wide, not in the
    /// sandbox). `None` when the helper does not check it
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub c_compiler: Option<CCompiler>,
    /// The sandbox the helper downloads its tools into (Rust toolchain, picotool...). `None` when
    /// it uses the tools of the system (`--system-toolchain`)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sandbox: Option<SandboxInfo>,
    /// `picotool version` of the picotool the helper runs (the sandbox's, or the one in `PATH`),
    /// `None` when there is none yet
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub picotool: Option<String>,
    /// `probe-rs --version` of the probe-rs the helper runs (`PATH`, or `~/.cargo/bin`), `None` when
    /// it has none (it does not download it)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub probe_rs: Option<String>,
}

/// What a picotool (or probe-rs) run did: its output, line by line, and how it ended
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct PicotoolRun {
    pub ok: bool,
    /// One line: what happened, or why it failed and what to do
    pub message: String,
    pub log: Vec<String>,
}

/// A step of a flashing through a debug probe (probe-rs), in order
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq, PartialOrd, Ord)]
#[serde(rename_all = "snake_case")]
pub enum ProbeStep {
    /// Attaching to the probe and the chip, preparing the flash algorithm
    Connecting,
    /// Reading the flash kept around what is written, before erasing it (`Reading flash`)
    Reading,
    Erasing,
    Programming,
    Verifying,
    /// Resetting the board into the new firmware
    Restarting,
}

/// How far the running flashing through a debug probe is (`GET /api/probe-rs/progress`)
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct ProbeProgress {
    /// The step it is at; `None` when no flashing runs
    pub step: Option<ProbeStep>,
    /// The share of the step done (0 to 100), when probe-rs tells it
    pub percent: Option<u8>,
    /// Since the flashing started
    pub elapsed_ms: u64,
}

/// The C/C++ compiler and linker of the system: Rust links with it, and some build scripts compile
/// C with it. It is installed system wide (gcc on Linux, the Command Line Developer Tools on macOS,
/// the MSVC Build Tools on Windows), never in the sandbox
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct CCompiler {
    pub found: bool,
    /// What was found (`cc (Debian 12.2.0-14) 12.2.0`, a Visual Studio path...)
    pub name: Option<String>,
    /// Why the build needs it and why it is not part of the sandbox (shown with the instructions)
    #[serde(default)]
    pub reason: String,
    /// How to install it, step by step, when not found
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub instructions: Vec<String>,
}

/// The sandbox of the helper: a directory of its own with the Rust toolchain (rustup, cargo, the
/// toolchain and targets the checkout selects, the crates it downloads) and the other tools
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct SandboxInfo {
    pub dir: String,
    /// rustup is installed in it (the toolchain and the targets come on demand)
    pub rustup: bool,
    /// The picotool program, once downloaded
    pub picotool: Option<String>,
    /// What it is installing now
    pub activity: Option<String>,
    /// Why the last installation failed
    pub error: Option<String>,
}

impl Health {
    pub fn has_target(&self, triple: &str) -> bool {
        self.targets.iter().any(|t| t == triple)
    }

    /// Whether the helper installs a missing toolchain or target by itself (its sandbox does)
    pub fn installs_tools(&self) -> bool {
        self.sandbox.is_some()
    }

    /// The helper can flash an RP2040 over USB with picotool (it has one, or downloads it)
    pub fn can_run_picotool(&self) -> bool {
        self.picotool.is_some() || self.installs_tools()
    }

    /// The system C compiler is known to be missing
    pub fn lacks_c_compiler(&self) -> bool {
        self.c_compiler.as_ref().is_some_and(|c| !c.found)
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "kebab-case")]
pub enum BuildState {
    Running,
    Succeeded,
    Failed,
    Cancelled,
}

impl BuildState {
    pub fn is_finished(&self) -> bool {
        *self != BuildState::Running
    }

    pub fn label(&self) -> String {
        match self {
            BuildState::Running => crate::t!("Building"),
            BuildState::Succeeded => crate::t!("Built"),
            BuildState::Failed => crate::t!("Failed"),
            BuildState::Cancelled => crate::t!("Cancelled"),
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct BuildStatus {
    pub id: String,
    pub state: BuildState,
    pub board: String,
    pub profile: String,
    /// [crate::BuildSpec::fingerprint] of what was built
    pub fingerprint: String,
    /// The command line run (environment and cargo arguments)
    pub command: String,
    /// Start time, milliseconds since the Unix epoch
    pub started_ms: u64,
    /// Time spent so far, or in total once finished
    pub elapsed_ms: u64,
    /// Lines in the log
    pub log_lines: usize,
    /// Why it failed (the first error of the build)
    pub error: Option<String>,
    /// The ELF of a successful build
    pub elf_name: Option<String>,
    pub elf_size: Option<u64>,
}

/// The parts of the sandbox that can be emptied, by id: the toolchains and tools, the firmware
/// builds, the downloaded source code
pub const SANDBOX_PARTS: [&str; 3] = ["toolchains", "builds", "sources"];

/// How much disk the sandbox takes, and which part takes it
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct SandboxUsage {
    pub dir: String,
    /// The whole sandbox, in bytes
    pub total: u64,
    /// One per [SANDBOX_PARTS] (the rest of `total`: the token and small files)
    pub parts: Vec<SandboxPart>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct SandboxPart {
    /// One of [SANDBOX_PARTS]
    pub id: String,
    pub label: String,
    /// What it holds and what emptying it means
    pub description: String,
    pub bytes: u64,
}

/// `1.2 GB`, `340 MB`, `12 KB`
pub fn human_size(bytes: u64) -> String {
    const UNITS: [&str; 5] = ["B", "KB", "MB", "GB", "TB"];
    let mut value = bytes as f64;
    let mut unit = 0;
    while value >= 1000.0 && unit < UNITS.len() - 1 {
        value /= 1000.0;
        unit += 1;
    }
    if unit == 0 || value >= 100.0 { format!("{value:.0} {}", UNITS[unit]) } else { format!("{value:.1} {}", UNITS[unit]) }
}

/// The body of an error answer
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct ApiError {
    /// `token`, `origin`, `host`, `invalid-spec`, `missing-target`, `missing-c-compiler`, `busy`,
    /// `not-found`, `not-ready`, `no-sandbox`, `catalog`, `internal`
    pub code: String,
    pub message: String,
    /// The details of an `invalid-spec` (one message per problem)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub details: Vec<String>,
    /// The running build of a `busy` answer
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub build: Option<BuildStatus>,
}

impl ApiError {
    pub fn new(code: &str, message: impl Into<String>) -> Self {
        ApiError { code: code.to_string(), message: message.into(), details: Vec::new(), build: None }
    }
}

/// The command that installs a missing target
pub fn target_install_command(triple: &str) -> String {
    format!("rustup target add {triple}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn status_round_trip() {
        let status = BuildStatus {
            id: "a1-1".into(),
            state: BuildState::Succeeded,
            board: "skr_mini_e3".into(),
            profile: "skr_pico_v1_fdm".into(),
            fingerprint: "0123456789abcdef".into(),
            command: "cargo build".into(),
            started_ms: 1,
            elapsed_ms: 2,
            log_lines: 3,
            error: None,
            elf_name: Some("printhor.elf".into()),
            elf_size: Some(4),
        };
        let json = serde_json::to_string(&status).unwrap();
        assert!(json.contains("\"state\":\"succeeded\""));
        assert_eq!(serde_json::from_str::<BuildStatus>(&json).unwrap(), status);
        assert_eq!((human_size(0), human_size(1500), human_size(340_000_000), human_size(1_234_000_000)), ("0 B".into(), "1.5 KB".into(), "340 MB".into(), "1.2 GB".into()));
        let error: ApiError = serde_json::from_str(r#"{"code":"token","message":"no"}"#).unwrap();
        assert_eq!(error, ApiError::new("token", "no"));
    }
}
