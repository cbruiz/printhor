//! The sandbox: a directory of the helper's own where it downloads every tool it needs, the same
//! way on Linux, macOS and Windows, without touching the user's installation:
//!
//! ```text
//! <sandbox>/
//!   rustup/      RUSTUP_HOME: the toolchains and targets
//!   cargo/       CARGO_HOME: rustup, cargo and rustc (proxies in bin/), the crates downloaded
//!   tools/       other programs: picotool-<version>/picotool/picotool
//!   downloads/   files being downloaded
//!   builds/      the cargo target directories: <checkout>-<hash>/<board>
//!   helper-token
//! ```
//!
//! Three parts can be emptied ([Sandbox::clean]), each measured by [Sandbox::usage]: the
//! toolchains and tools (`rustup/`, `cargo/bin/`, `tools/`, `downloads/`: installed again on the
//! next build), the firmware builds (`builds/`: the next build of each board starts from scratch)
//! and the downloaded source code (`cargo/registry/`, `cargo/git/`: the crates, downloaded again).
//!
//! The default place is `~/.printhor-studio` (`%LOCALAPPDATA%\printhor-studio` on Windows), or
//! `$PRINTHOR_STUDIO_HOME`. It is shared by every checkout, so the toolchain is downloaded once.
//!
//! rustup comes from `static.rust-lang.org` (checked against its published SHA-256), then installs
//! the toolchain the checkout's `rust-toolchain.toml` selects and the targets of the boards, on
//! demand. picotool comes from the Raspberry Pi `pico-sdk-tools` releases, checked against pinned
//! SHA-256 sums.
//!
//! The one thing the sandbox cannot hold is the C/C++ compiler and linker of the system: see
//! [crate::system].

use std::ffi::{OsStr, OsString};
use std::fs::File;
use std::io::{BufReader, Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::{Arc, Mutex};

use sha2::{Digest, Sha256};
use studio_core::helper::{SANDBOX_PARTS, SandboxInfo, SandboxPart, SandboxUsage};
use studio_core::t;
use studio_extract::cargo;

use crate::toolchain::Toolchain;

/// Suffix of executables (`.exe` on Windows)
pub const EXE: &str = std::env::consts::EXE_SUFFIX;

/// Where the progress of an installation goes (the build log, the terminal)
pub type Log = Arc<dyn Fn(&str) + Send + Sync>;

/// The picotool release downloaded
pub const PICOTOOL_VERSION: &str = "2.3.1";
const PICOTOOL_RELEASE: &str = "v2.3.1-0";

/// The picotool archive of this platform and its SHA-256 (from the GitHub release)
fn picotool_asset() -> Option<(&'static str, &'static str)> {
    Some(match (std::env::consts::OS, std::env::consts::ARCH) {
        // A universal binary (x86_64 and arm64) with its libusb
        ("macos", _) => ("picotool-2.3.1-mac.zip", "7bb3cea5d9f1b000fc758cf4b54774fda5c16a9899d342ef6b0c30138988793b"),
        ("linux", "x86_64") => {
            ("picotool-2.3.1-x86_64-lin.tar.gz", "878a1a1e7d8336b8be60300c7218f366d9790c0d3a211b181d6d172e80b1248e")
        }
        ("linux", "aarch64") => {
            ("picotool-2.3.1-aarch64-lin.tar.gz", "8cce5579c92e77c0439f34d4f49d37b1dc7d1e7c455233398f2e7b49599f67aa")
        }
        // Windows on ARM runs the x64 build
        ("windows", _) => ("picotool-2.3.1-x64-win.zip", "68730be0813f8f35be2cca147cf7f1572662d5dcf0f5ba468e02a6dd9e85db2b"),
        _ => return None,
    })
}

/// The rustup host triple of this computer
pub fn host_triple() -> Option<&'static str> {
    let musl = cfg!(target_env = "musl");
    Some(match (std::env::consts::OS, std::env::consts::ARCH) {
        ("macos", "aarch64") => "aarch64-apple-darwin",
        ("macos", "x86_64") => "x86_64-apple-darwin",
        ("linux", "x86_64") if musl => "x86_64-unknown-linux-musl",
        ("linux", "x86_64") => "x86_64-unknown-linux-gnu",
        ("linux", "aarch64") if musl => "aarch64-unknown-linux-musl",
        ("linux", "aarch64") => "aarch64-unknown-linux-gnu",
        ("windows", "x86_64") => "x86_64-pc-windows-msvc",
        ("windows", "aarch64") => "aarch64-pc-windows-msvc",
        _ => return None,
    })
}

#[derive(Debug, Default)]
struct Progress {
    activity: Option<String>,
    error: Option<String>,
}

#[derive(Debug)]
pub struct Sandbox {
    root: PathBuf,
    /// Held while installing: one installation at a time (the startup setup, a build)
    pub lock: Arc<tokio::sync::Mutex<()>>,
    progress: Mutex<Progress>,
}

impl Sandbox {
    /// `$PRINTHOR_STUDIO_HOME`, else `~/.printhor-studio` (`%LOCALAPPDATA%\printhor-studio` on
    /// Windows)
    pub fn default_dir() -> Option<PathBuf> {
        if let Some(dir) = std::env::var_os("PRINTHOR_STUDIO_HOME").filter(|d| !d.is_empty()) {
            return Some(PathBuf::from(dir));
        }
        if cfg!(windows) {
            std::env::var_os("LOCALAPPDATA").filter(|d| !d.is_empty()).map(|d| PathBuf::from(d).join("printhor-studio"))
        } else {
            std::env::var_os("HOME").filter(|d| !d.is_empty()).map(|h| PathBuf::from(h).join(".printhor-studio"))
        }
    }

    /// The sandbox at `root` (created, with its sub-directories)
    pub fn open(root: &Path) -> std::io::Result<Self> {
        std::fs::create_dir_all(root)?;
        let root = root.canonicalize()?;
        // Windows canonical paths are verbatim (`\\?\C:\...`), which some build scripts mishandle
        let root = strip_verbatim(root);
        let sandbox = Sandbox { root, lock: Arc::default(), progress: Mutex::default() };
        for dir in [sandbox.rustup_home(), sandbox.cargo_home(), sandbox.tools_dir(), sandbox.downloads(), sandbox.builds_dir()] {
            std::fs::create_dir_all(dir)?;
        }
        Ok(sandbox)
    }

    pub fn root(&self) -> &Path {
        &self.root
    }

    pub fn rustup_home(&self) -> PathBuf {
        self.root.join("rustup")
    }

    pub fn cargo_home(&self) -> PathBuf {
        self.root.join("cargo")
    }

    pub fn tools_dir(&self) -> PathBuf {
        self.root.join("tools")
    }

    fn downloads(&self) -> PathBuf {
        self.root.join("downloads")
    }

    pub fn builds_dir(&self) -> PathBuf {
        self.root.join("builds")
    }

    /// Where the builds of a checkout go (one target directory per board inside): its directory
    /// name and a hash of its path, so checkouts sharing the sandbox stay apart
    pub fn builds_for(&self, checkout: &Path) -> PathBuf {
        let name = checkout.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_else(|| "printhor".into());
        let name: String = name.chars().map(|c| if c.is_ascii_alphanumeric() || c == '-' || c == '_' { c } else { '_' }).collect();
        let hash = hex(&Sha256::digest(checkout.to_string_lossy().as_bytes())[..4]);
        self.builds_dir().join(format!("{name}-{hash}"))
    }

    pub fn token_file(&self) -> PathBuf {
        self.root.join("helper-token")
    }

    /// The directories of a part ([SANDBOX_PARTS]), with its label and description
    fn part(&self, id: &str) -> Option<(Vec<PathBuf>, String, String)> {
        let cargo = self.cargo_home();
        Some(match id {
            "toolchains" => (
                vec![self.rustup_home(), cargo.join("bin"), self.tools_dir(), self.downloads()],
                t!("Toolchains and tools"),
                t!("rustup, the Rust toolchains and targets, picotool. Installed again (downloaded) on the next build."),
            ),
            "builds" => (
                vec![self.builds_dir()],
                t!("Firmware builds"),
                t!("The cargo target directories of every board and checkout, with the firmware built. The next build \
                 of each board starts from scratch (about a minute)."),
            ),
            "sources" => (
                vec![cargo.join("registry"), cargo.join("git")],
                t!("Downloaded source code"),
                t!("The source code of the crates the firmware uses, downloaded by cargo. Downloaded again on the \
                 next build."),
            ),
            _ => return None,
        })
    }

    /// Measures the sandbox and each of its parts (walks the directories: a second or two)
    pub fn usage(&self) -> SandboxUsage {
        let parts = SANDBOX_PARTS
            .iter()
            .filter_map(|id| {
                let (dirs, label, description) = self.part(id)?;
                Some(SandboxPart {
                    id: id.to_string(),
                    label,
                    description,
                    bytes: dirs.iter().map(|d| tree_size(d)).sum(),
                })
            })
            .collect();
        SandboxUsage { dir: self.root.display().to_string(), total: tree_size(&self.root), parts }
    }

    /// Empties a part (the caller makes sure nothing builds or installs meanwhile): the bytes freed
    pub fn clean(&self, id: &str) -> Result<u64, String> {
        let (dirs, label, _) = self.part(id).ok_or_else(|| t!("no part `{id}` (one of {parts})", id = id, parts = SANDBOX_PARTS.join(", ")))?;
        let mut freed = 0;
        for dir in dirs {
            let size = tree_size(&dir);
            remove_tree(&dir).map_err(|e| t!("cannot empty {part} ({dir}): {error}", part = label, dir = dir.display(), error = e))?;
            freed += size;
        }
        for dir in [self.rustup_home(), self.tools_dir(), self.downloads(), self.builds_dir()] {
            std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
        }
        if id == "toolchains" {
            self.progress.lock().unwrap_or_else(|e| e.into_inner()).error = None;
        }
        Ok(freed)
    }

    /// A program of the Rust toolchain (`cargo`, `rustc`, `rustup`): the rustup proxies
    pub fn bin(&self, name: &str) -> PathBuf {
        self.cargo_home().join("bin").join(format!("{name}{EXE}"))
    }

    pub fn has_rustup(&self) -> bool {
        self.bin("rustup").is_file()
    }

    fn picotool_dir(&self) -> PathBuf {
        self.tools_dir().join(format!("picotool-{PICOTOOL_VERSION}")).join("picotool")
    }

    pub fn picotool(&self) -> PathBuf {
        self.picotool_dir().join(format!("picotool{EXE}"))
    }

    /// The environment of the programs run in the sandbox: its rustup and cargo homes, its tools
    /// first in `PATH`
    pub fn env_vars(&self) -> Vec<(OsString, OsString)> {
        let mut paths = vec![self.cargo_home().join("bin"), self.picotool_dir()];
        let system = std::env::var_os("PATH").unwrap_or_default();
        paths.extend(std::env::split_paths(&system));
        let path = std::env::join_paths(paths).unwrap_or(system);
        vec![
            ("RUSTUP_HOME".into(), self.rustup_home().into()),
            ("CARGO_HOME".into(), self.cargo_home().into()),
            ("PATH".into(), path),
            // rustup-init would warn about the rustup of the system
            ("RUSTUP_INIT_SKIP_PATH_CHECK".into(), "yes".into()),
        ]
    }

    /// A command of the sandbox: its environment, without what the helper's own cargo set
    fn command(&self, program: impl AsRef<OsStr>, dir: Option<&Path>) -> Command {
        let mut command = Command::new(program);
        for var in cargo::inherited_vars() {
            command.env_remove(var);
        }
        command.envs(self.env_vars());
        if let Some(dir) = dir {
            command.current_dir(dir);
        }
        command
    }

    pub fn info(&self) -> SandboxInfo {
        let progress = self.progress.lock().unwrap_or_else(|e| e.into_inner());
        let picotool = self.picotool();
        SandboxInfo {
            dir: self.root.display().to_string(),
            rustup: self.has_rustup(),
            picotool: picotool.is_file().then(|| picotool.display().to_string()),
            activity: progress.activity.clone(),
            error: progress.error.clone(),
        }
    }

    /// Runs one installation step, shown as the current activity (and as the last error if it
    /// fails)
    fn step<T>(&self, what: &str, log: &Log, f: impl FnOnce() -> Result<T, String>) -> Result<T, String> {
        log(&format!("[sandbox] {what}"));
        self.progress.lock().unwrap_or_else(|e| e.into_inner()).activity = Some(what.to_string());
        let result = f();
        let mut progress = self.progress.lock().unwrap_or_else(|e| e.into_inner());
        progress.activity = None;
        match &result {
            Ok(_) => progress.error = None,
            Err(e) => progress.error = Some(format!("{what}: {e}")),
        }
        result
    }

    /// Installs rustup (without a toolchain: the checkout selects it)
    pub fn ensure_rustup(&self, log: &Log) -> Result<(), String> {
        if self.has_rustup() {
            return Ok(());
        }
        self.step("installing rustup", log, || {
            let triple = host_triple().ok_or_else(|| {
                format!("rustup has no build for {} {}", std::env::consts::OS, std::env::consts::ARCH)
            })?;
            let url = format!("https://static.rust-lang.org/rustup/dist/{triple}/rustup-init{EXE}");
            let published = fetch_text(&format!("{url}.sha256"))?;
            let sha = published.split_whitespace().next().unwrap_or_default().to_ascii_lowercase();
            if !is_sha256(&sha) {
                return Err(format!("unexpected checksum file for {url}"));
            }
            let installer = self.downloads().join(format!("rustup-init{EXE}"));
            download(&url, &installer, &sha, log)?;
            make_executable(&installer)?;
            let mut command = self.command(&installer, None);
            command.args(["-y", "--no-modify-path", "--profile", "minimal", "--default-toolchain", "none"]);
            let result = run_logged(command, log);
            let _ = std::fs::remove_file(&installer);
            result?;
            if self.has_rustup() { Ok(()) } else { Err("rustup-init finished without installing rustup".into()) }
        })
    }

    /// Installs the toolchain `dir` selects (its `rust-toolchain.toml`, else stable)
    pub fn ensure_toolchain(&self, dir: &Path, log: &Log) -> Result<(), String> {
        if Toolchain::probe(dir, Some(self)).rustc.is_some() {
            return Ok(());
        }
        self.step("installing the Rust toolchain (a few hundred MB, once)", log, || {
            let mut command = self.command(self.bin("rustup"), Some(dir));
            if has_toolchain_file(dir) {
                // No toolchain named: the one of rust-toolchain.toml, with its components
                command.args(["toolchain", "install"]);
            } else {
                command.args(["default", "stable"]);
            }
            run_logged(command, log)?;
            match Toolchain::probe(dir, Some(self)).rustc {
                Some(rustc) => {
                    log(&format!("[sandbox] {rustc}"));
                    Ok(())
                }
                None => Err("rustup installed no usable toolchain".into()),
            }
        })
    }

    /// Installs a target of the toolchain `dir` selects
    pub fn ensure_target(&self, dir: &Path, triple: &str, log: &Log) -> Result<(), String> {
        if Toolchain::probe(dir, Some(self)).has_target(triple) {
            return Ok(());
        }
        self.step(&format!("installing the Rust target {triple}"), log, || {
            let mut command = self.command(self.bin("rustup"), Some(dir));
            command.args(["target", "add", triple]);
            run_logged(command, log)?;
            if Toolchain::probe(dir, Some(self)).has_target(triple) {
                Ok(())
            } else {
                Err(format!("rustup did not install {triple}"))
            }
        })
    }

    /// What a build of `triple` from `dir` needs: rustup, the toolchain, the target
    pub fn prepare_build(&self, dir: &Path, triple: &str, log: &Log) -> Result<(), String> {
        self.ensure_rustup(log)?;
        self.ensure_toolchain(dir, log)?;
        self.ensure_target(dir, triple, log)
    }

    /// Downloads picotool (the RP2040 tool: BOOTSEL reboot, loading UF2/ELF over USB)
    pub fn ensure_picotool(&self, log: &Log) -> Result<PathBuf, String> {
        let program = self.picotool();
        if program.is_file() {
            return Ok(program);
        }
        self.step(&format!("downloading picotool {PICOTOOL_VERSION}"), log, || {
            let (asset, sha) = picotool_asset().ok_or_else(|| {
                format!("no picotool build for {} {}", std::env::consts::OS, std::env::consts::ARCH)
            })?;
            let url = format!("https://github.com/raspberrypi/pico-sdk-tools/releases/download/{PICOTOOL_RELEASE}/{asset}");
            let archive = self.downloads().join(asset);
            download(&url, &archive, sha, log)?;
            let dest = self.tools_dir().join(format!("picotool-{PICOTOOL_VERSION}"));
            let staging = self.tools_dir().join(format!("picotool-{PICOTOOL_VERSION}.part"));
            let _ = std::fs::remove_dir_all(&staging);
            let extracted = extract(&archive, &staging);
            let _ = std::fs::remove_file(&archive);
            extracted?;
            let _ = std::fs::remove_dir_all(&dest);
            std::fs::rename(&staging, &dest).map_err(|e| format!("cannot move picotool into place: {e}"))?;
            make_executable(&program)?;
            if !program.is_file() {
                return Err(format!("the archive has no {}", program.display()));
            }
            log(&format!("[sandbox] picotool in {}", program.display()));
            Ok(program)
        })
    }

    /// Everything, ahead of time: rustup, the toolchain of `dir`, the `targets`, picotool. Goes on
    /// after a failure (it is reported) and gives the failures
    pub fn provision(&self, dir: &Path, targets: &[String], log: &Log) -> Vec<String> {
        let mut failures = Vec::new();
        match self.ensure_rustup(log).and_then(|_| self.ensure_toolchain(dir, log)) {
            Ok(()) => {
                for triple in targets {
                    if let Err(e) = self.ensure_target(dir, triple, log) {
                        failures.push(format!("target {triple}: {e}"));
                    }
                }
            }
            Err(e) => failures.push(format!("Rust toolchain: {e}")),
        }
        if let Err(e) = self.ensure_picotool(log) {
            failures.push(format!("picotool: {e}"));
        }
        for failure in &failures {
            log(&format!("[sandbox] failed: {failure}"));
        }
        failures
    }
}

/// The bytes of the files under `path` (symbolic links are not followed)
fn tree_size(path: &Path) -> u64 {
    let mut total = 0;
    let mut pending = vec![path.to_path_buf()];
    while let Some(path) = pending.pop() {
        let Ok(meta) = std::fs::symlink_metadata(&path) else { continue };
        if meta.is_dir() {
            if let Ok(entries) = std::fs::read_dir(&path) {
                pending.extend(entries.filter_map(Result::ok).map(|e| e.path()));
            }
        } else {
            total += meta.len();
        }
    }
    total
}

/// Removes a directory and everything in it (nothing when it is not there). Read-only files
/// (rustup's, on Windows) are made writable first when a plain removal fails
fn remove_tree(path: &Path) -> std::io::Result<()> {
    if std::fs::symlink_metadata(path).is_err() {
        return Ok(());
    }
    if std::fs::remove_dir_all(path).is_ok() {
        return Ok(());
    }
    let mut pending = vec![path.to_path_buf()];
    while let Some(path) = pending.pop() {
        let Ok(meta) = std::fs::symlink_metadata(&path) else { continue };
        let mut permissions = meta.permissions();
        if permissions.readonly() {
            #[allow(clippy::permissions_set_readonly_false)]
            permissions.set_readonly(false);
            let _ = std::fs::set_permissions(&path, permissions);
        }
        if meta.is_dir()
            && let Ok(entries) = std::fs::read_dir(&path)
        {
            pending.extend(entries.filter_map(Result::ok).map(|e| e.path()));
        }
    }
    std::fs::remove_dir_all(path)
}

/// `\\?\C:\x` → `C:\x` (leaves UNC and other paths alone)
fn strip_verbatim(path: PathBuf) -> PathBuf {
    let text = path.to_string_lossy();
    match text.strip_prefix(r"\\?\") {
        Some(rest) if rest.as_bytes().get(1) == Some(&b':') => PathBuf::from(rest),
        _ => path,
    }
}

/// A `rust-toolchain(.toml)` in `dir` or above
fn has_toolchain_file(dir: &Path) -> bool {
    dir.ancestors().any(|d| d.join("rust-toolchain.toml").is_file() || d.join("rust-toolchain").is_file())
}

fn is_sha256(text: &str) -> bool {
    text.len() == 64 && text.bytes().all(|b| b.is_ascii_hexdigit())
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

fn agent() -> ureq::Agent {
    ureq::Agent::config_builder()
        .user_agent(concat!("printhor-studio-helper/", env!("CARGO_PKG_VERSION")))
        .timeout_connect(Some(std::time::Duration::from_secs(30)))
        .build()
        .into()
}

/// A small text file over HTTPS
fn fetch_text(url: &str) -> Result<String, String> {
    agent()
        .get(url)
        .call()
        .map_err(|e| format!("cannot download {url}: {e}"))?
        .body_mut()
        .read_to_string()
        .map_err(|e| format!("cannot download {url}: {e}"))
}

/// Downloads `url` into `dest`, checking its SHA-256 (nothing is left behind on a mismatch)
pub fn download(url: &str, dest: &Path, sha256: &str, log: &Log) -> Result<(), String> {
    let fail = |e: &dyn std::fmt::Display| format!("cannot download {url}: {e}");
    let mut response = agent().get(url).call().map_err(|e| fail(&e))?;
    let total = response
        .headers()
        .get("content-length")
        .and_then(|v| v.to_str().ok())
        .and_then(|v| v.parse::<u64>().ok());
    let mut reader = response.body_mut().as_reader();
    let partial = dest.with_extension("part");
    let mut file = File::create(&partial).map_err(|e| format!("cannot write {}: {e}", partial.display()))?;
    let mut hasher = Sha256::new();
    let mut buffer = vec![0u8; 64 * 1024];
    let (mut done, mut shown) = (0u64, 0u64);
    let result = loop {
        let n = match reader.read(&mut buffer) {
            Ok(0) => break Ok(()),
            Ok(n) => n,
            Err(e) => break Err(fail(&e)),
        };
        hasher.update(&buffer[..n]);
        if let Err(e) = file.write_all(&buffer[..n]) {
            break Err(format!("cannot write {}: {e}", partial.display()));
        }
        done += n as u64;
        // Every 10 % (every 10 MB when the size is unknown)
        let step = total.map(|t| (t / 10).max(1)).unwrap_or(10 << 20);
        if done / step > shown {
            shown = done / step;
            match total {
                Some(t) => log(&format!("[sandbox]   {} / {} MB", done >> 20, t >> 20)),
                None => log(&format!("[sandbox]   {} MB", done >> 20)),
            }
        }
    };
    drop(file);
    let result = result.and_then(|_| {
        let got = hex(&hasher.finalize());
        if got.eq_ignore_ascii_case(sha256) {
            Ok(())
        } else {
            Err(format!("{url} does not match its checksum (got {got}, expected {sha256})"))
        }
    });
    match result {
        Ok(()) => std::fs::rename(&partial, dest).map_err(|e| format!("cannot write {}: {e}", dest.display())),
        Err(e) => {
            let _ = std::fs::remove_file(&partial);
            Err(e)
        }
    }
}

/// Unpacks a `.zip` or `.tar.gz` into `dest` (entries escaping it are refused)
fn extract(archive: &Path, dest: &Path) -> Result<(), String> {
    let fail = |e: &dyn std::fmt::Display| format!("cannot unpack {}: {e}", archive.display());
    std::fs::create_dir_all(dest).map_err(|e| fail(&e))?;
    let file = File::open(archive).map_err(|e| fail(&e))?;
    let name = archive.to_string_lossy();
    if name.ends_with(".zip") {
        let mut zip = zip::ZipArchive::new(BufReader::new(file)).map_err(|e| fail(&e))?;
        for i in 0..zip.len() {
            let mut entry = zip.by_index(i).map_err(|e| fail(&e))?;
            let Some(relative) = entry.enclosed_name() else {
                return Err(fail(&format!("unsafe entry `{}`", String::from_utf8_lossy(entry.name_raw()))));
            };
            let path = dest.join(relative);
            if entry.is_dir() {
                std::fs::create_dir_all(&path).map_err(|e| fail(&e))?;
                continue;
            }
            if let Some(parent) = path.parent() {
                std::fs::create_dir_all(parent).map_err(|e| fail(&e))?;
            }
            let mut out = File::create(&path).map_err(|e| fail(&e))?;
            std::io::copy(&mut entry, &mut out).map_err(|e| fail(&e))?;
            #[cfg(unix)]
            if let Some(mode) = entry.unix_mode() {
                use std::os::unix::fs::PermissionsExt;
                let _ = std::fs::set_permissions(&path, std::fs::Permissions::from_mode(mode & 0o777));
            }
        }
        Ok(())
    } else if name.ends_with(".tar.gz") || name.ends_with(".tgz") {
        // `unpack` keeps every entry inside `dest`
        tar::Archive::new(flate2::read::GzDecoder::new(BufReader::new(file))).unpack(dest).map_err(|e| fail(&e))
    } else {
        Err(fail(&"unknown archive format"))
    }
}

fn make_executable(path: &Path) -> Result<(), String> {
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        if path.is_file() {
            std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o755))
                .map_err(|e| format!("cannot make {} executable: {e}", path.display()))?;
        }
    }
    let _ = path;
    Ok(())
}

/// Runs a command, sending its output to `log` line by line (progress bars too: `\r` ends a line)
pub fn run_logged(command: Command, log: &Log) -> Result<(), String> {
    run_logged_for(command, log, None)
}

/// [run_logged], stopping the program after `timeout` (an error that says so)
pub fn run_logged_for(mut command: Command, log: &Log, timeout: Option<std::time::Duration>) -> Result<(), String> {
    let program = Path::new(command.get_program()).file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
    command.stdin(Stdio::null()).stdout(Stdio::piped()).stderr(Stdio::piped());
    let mut child = command.spawn().map_err(|e| format!("cannot run {program}: {e}"))?;
    let pumps: Vec<_> = [child.stdout.take().map(|o| Box::new(o) as Box<dyn Read + Send>), child.stderr.take().map(|e| Box::new(e) as Box<dyn Read + Send>)]
        .into_iter()
        .flatten()
        .map(|mut stream| {
            let log = log.clone();
            std::thread::spawn(move || {
                let mut pending = Vec::new();
                let mut buffer = [0u8; 4096];
                let flush = |pending: &mut Vec<u8>| {
                    let line = String::from_utf8_lossy(pending).trim().to_string();
                    if !line.is_empty() {
                        log(&line);
                    }
                    pending.clear();
                };
                while let Ok(n) = stream.read(&mut buffer) {
                    if n == 0 {
                        break;
                    }
                    for &b in &buffer[..n] {
                        if b == b'\n' || b == b'\r' {
                            flush(&mut pending);
                        } else {
                            pending.push(b);
                        }
                    }
                }
                flush(&mut pending);
            })
        })
        .collect();
    let deadline = timeout.map(|t| std::time::Instant::now() + t);
    let status = loop {
        match child.try_wait() {
            Ok(Some(status)) => break Ok(status),
            Ok(None) if deadline.is_some_and(|d| std::time::Instant::now() >= d) => {
                let _ = child.kill();
                let _ = child.wait();
                break Err(format!("{program} did not return in {} s: stopped", timeout.unwrap_or_default().as_secs()));
            }
            Ok(None) => std::thread::sleep(std::time::Duration::from_millis(50)),
            Err(e) => break Err(format!("{program} did not finish: {e}")),
        }
    };
    for pump in pumps {
        let _ = pump.join();
    }
    let status = status?;
    if status.success() { Ok(()) } else { Err(format!("{program} exited with {status}")) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn layout_and_environment() {
        let dir = std::env::temp_dir().join(format!("studio-sandbox-{}", std::process::id()));
        let sandbox = Sandbox::open(&dir).unwrap();
        assert!(sandbox.rustup_home().is_dir() && sandbox.cargo_home().is_dir() && sandbox.tools_dir().is_dir());
        assert!(!sandbox.has_rustup());
        assert!(sandbox.bin("cargo").ends_with(format!("cargo/bin/cargo{EXE}")));
        let env = sandbox.env_vars();
        let path = env.iter().find(|(k, _)| k == "PATH").unwrap().1.clone();
        assert_eq!(std::env::split_paths(&path).next().unwrap(), sandbox.cargo_home().join("bin"));
        assert!(env.iter().any(|(k, v)| k == "CARGO_HOME" && *v == sandbox.cargo_home().into_os_string()));
        let info = sandbox.info();
        assert!(!info.rustup && info.picotool.is_none() && info.activity.is_none());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn measures_and_cleans_parts() {
        let dir = std::env::temp_dir().join(format!("studio-clean-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let sandbox = Sandbox::open(&dir).unwrap();
        let write = |path: PathBuf, len: usize| {
            std::fs::create_dir_all(path.parent().unwrap()).unwrap();
            std::fs::write(path, vec![0u8; len]).unwrap();
        };
        write(sandbox.rustup_home().join("toolchains/stable/lib/x"), 1000);
        write(sandbox.bin("rustup"), 100);
        write(sandbox.picotool(), 10);
        let builds = sandbox.builds_for(Path::new("/home/me/printhor"));
        assert!(builds.file_name().unwrap().to_string_lossy().starts_with("printhor-"));
        write(builds.join("skr/thumbv6m-none-eabi/release/printhor"), 5000);
        write(sandbox.cargo_home().join("registry/src/index/embassy/lib.rs"), 300);
        write(sandbox.cargo_home().join("git/checkouts/x"), 20);
        write(sandbox.token_file(), 7);
        let usage = sandbox.usage();
        let bytes = |id: &str| usage.parts.iter().find(|p| p.id == id).unwrap().bytes;
        assert_eq!((bytes("toolchains"), bytes("builds"), bytes("sources"), usage.total), (1110, 5000, 320, 6437));

        assert_eq!(sandbox.clean("builds").unwrap(), 5000);
        assert!(sandbox.builds_dir().is_dir() && !builds.exists());
        assert_eq!(sandbox.clean("sources").unwrap(), 320);
        assert_eq!(sandbox.clean("toolchains").unwrap(), 1110);
        assert!(!sandbox.has_rustup() && sandbox.rustup_home().is_dir());
        assert!(sandbox.token_file().is_file(), "the token stays");
        assert_eq!(sandbox.usage().total, 7);
        assert!(sandbox.clean("nope").is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn helpers() {
        assert!(is_sha256(&"a".repeat(64)) && !is_sha256("abc"));
        assert_eq!(hex(&[0, 0xab, 0x10]), "00ab10");
        assert_eq!(strip_verbatim(PathBuf::from(r"\\?\C:\Users\x")), PathBuf::from(r"C:\Users\x"));
        assert_eq!(strip_verbatim(PathBuf::from("/home/x")), PathBuf::from("/home/x"));
        assert!(host_triple().is_some());
    }

    #[test]
    fn unpacks_archives_safely() {
        let dir = std::env::temp_dir().join(format!("studio-extract-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        // A zip with a program and an entry escaping the destination
        let good = dir.join("good.zip");
        {
            let mut zip = zip::ZipWriter::new(File::create(&good).unwrap());
            let options = zip::write::SimpleFileOptions::default().unix_permissions(0o755);
            zip.start_file("picotool/picotool", options).unwrap();
            zip.write_all(b"#!/bin/sh\n").unwrap();
            zip.finish().unwrap();
        }
        extract(&good, &dir.join("out")).unwrap();
        assert!(dir.join("out/picotool/picotool").is_file());
        let bad = dir.join("bad.zip");
        {
            let mut zip = zip::ZipWriter::new(File::create(&bad).unwrap());
            zip.start_file("../evil", zip::write::SimpleFileOptions::default()).unwrap();
            zip.finish().unwrap();
        }
        assert!(extract(&bad, &dir.join("out2")).unwrap_err().contains("unsafe entry"));
        assert!(!dir.join("evil").exists());
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Downloads for real (a few hundred MB): `STUDIO_SANDBOX_TEST=<dir> cargo test -p studio-helper
    /// -- --ignored real_installation --nocapture`
    #[test]
    #[ignore]
    fn real_installation() {
        let root = PathBuf::from(std::env::var_os("STUDIO_SANDBOX_TEST").expect("STUDIO_SANDBOX_TEST=<dir>"));
        let sandbox = Sandbox::open(&root.join("sandbox")).unwrap();
        let project = root.join("project");
        std::fs::create_dir_all(&project).unwrap();
        std::fs::write(project.join("rust-toolchain.toml"), "[toolchain]\nchannel = \"stable\"\nprofile = \"minimal\"\n").unwrap();
        let log: Log = Arc::new(|line: &str| println!("{line}"));
        let failures = sandbox.provision(&project, &["thumbv6m-none-eabi".to_string()], &log);
        assert!(failures.is_empty(), "{failures:?}");
        let toolchain = Toolchain::probe(&project, Some(&sandbox));
        assert!(toolchain.rustc.is_some() && toolchain.has_target("thumbv6m-none-eabi"), "{toolchain:?}");
        assert!(toolchain.sysroot.unwrap().starts_with(sandbox.rustup_home()));
        let version = Command::new(sandbox.picotool()).arg("version").output().unwrap();
        assert!(String::from_utf8_lossy(&version.stdout).contains(PICOTOOL_VERSION));
        // Again: nothing to do
        assert!(sandbox.provision(&project, &["thumbv6m-none-eabi".to_string()], &log).is_empty());
        assert!(sandbox.info().error.is_none());
    }
}
