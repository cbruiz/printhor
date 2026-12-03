//! The builds: a configuration checked against the catalog of the checkout ([plan]), then cargo
//! run on it ([Registry::start]) with its log kept for the followers, and the ELF kept in memory.
//!
//! With a sandbox, a build first installs what it lacks (rustup, the toolchain, the board's
//! target), in its log. One build runs at a time. Each board has a target directory of its own
//! (`<checkout>/target/studio/<board>`), so the next build of a board is incremental. A few
//! finished builds are remembered ([MAX_BUILDS]).

use std::collections::{BTreeMap, VecDeque};
use std::path::PathBuf;
use std::process::Stdio;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use axum::http::StatusCode;
use studio_core::helper::{ApiError, BuildState, BuildStatus, CCompiler, DEFMT_LEVELS, target_install_command};
use studio_core::validate::{self, Severity};
use studio_core::{BuildSpec, Catalog};
use studio_extract::cargo;
use tokio::io::{AsyncBufReadExt, BufReader};
use tokio::process::{Child, Command};
use tokio::sync::{Notify, watch};

use crate::sandbox::{Log, Sandbox};
use studio_core::t;
use crate::toolchain::Toolchain;
use crate::{Config, Failure};

/// Finished builds remembered (with their ELF, a few MB each)
pub const MAX_BUILDS: usize = 6;
/// Lines kept in a log
pub const MAX_LOG_LINES: usize = 20_000;

/// A configuration ready to build
#[derive(Clone, Debug)]
pub struct Plan {
    pub spec: BuildSpec,
    pub board: String,
    pub target: String,
    /// Run from here (`<checkout>/printhor`)
    pub dir: PathBuf,
    pub args: Vec<String>,
    pub env: BTreeMap<String, String>,
    pub target_dir: PathBuf,
    /// The ELF when cargo does not report it: `<target dir>/<triple>/<profile>/printhor`
    pub artifact: PathBuf,
    pub command_line: String,
    /// What the checks found (warnings), logged first
    pub notes: Vec<String>,
}

/// Checks a configuration against the catalog (no unknown feature or parameter, values of the
/// right type, no blocking problem) and gives the build it describes
pub fn plan(config: &Config, catalog: &Catalog, spec: &BuildSpec) -> Result<Plan, Failure> {
    let invalid = |message: String, details: Vec<String>| {
        let mut error = ApiError::new("invalid-spec", message);
        error.details = details;
        Failure::new(StatusCode::BAD_REQUEST, error)
    };
    // A configuration saved before a profile was renamed or removed follows the checkout
    let mut adapted = spec.clone();
    adapted.adapt_to(catalog);
    let spec = &adapted;
    let resolved = spec.resolve(catalog).map_err(|e| invalid(t!("this configuration does not match the checkout: {error}", error = e), Vec::new()))?;
    if let Some(level) = &spec.defmt_log
        && !DEFMT_LEVELS.contains(&level.as_str())
    {
        return Err(invalid(t!("unknown DEFMT_LOG level `{level}` (one of {levels})", level = level, levels = DEFMT_LEVELS.join(", ")), Vec::new()));
    }
    let env = resolved.env().map_err(|e| invalid(e.to_string(), Vec::new()))?;
    let issues = validate::validate(catalog, spec);
    let errors: Vec<String> = issues.iter().filter(|i| i.severity == Severity::Error).map(|i| i.message.clone()).collect();
    if !errors.is_empty() {
        return Err(invalid(t!("{n} blocking problem(s)", n = errors.len()), errors));
    }
    let notes = issues.iter().filter(|i| i.severity == Severity::Warning).map(|i| format!("warning: {}", i.message)).collect();
    let target_dir = config.target_root.join(&resolved.board.id);
    Ok(Plan {
        spec: spec.clone(),
        board: resolved.board.id.clone(),
        target: resolved.board.target.clone(),
        dir: config.printhor_dir.join("printhor"),
        args: resolved.cargo_args(),
        env,
        artifact: target_dir.join(resolved.artifact_path()),
        target_dir,
        command_line: resolved.command_line().map_err(|e| invalid(e.to_string(), Vec::new()))?,
        notes,
    })
}

/// Fails when the toolchain of the checkout lacks the target of the board
pub fn check_target(toolchain: &Toolchain, triple: &str) -> Result<(), Failure> {
    if toolchain.rustc.is_none() {
        return Err(Failure::new(
            StatusCode::BAD_REQUEST,
            ApiError::new("missing-target", t!("no Rust toolchain found: install it from https://rustup.rs")),
        ));
    }
    if !toolchain.has_target(triple) {
        return Err(Failure::new(
            StatusCode::BAD_REQUEST,
            ApiError::new(
                "missing-target",
                t!("the Rust target {triple} is not installed: run `{command}`", triple = triple, command = target_install_command(triple)),
            ),
        ));
    }
    Ok(())
}

/// Fails when the system has no C compiler (with the steps to install it)
pub fn check_c_compiler(c: &CCompiler) -> Result<(), Failure> {
    if c.found {
        return Ok(());
    }
    let mut error = ApiError::new(
        "missing-c-compiler",
        t!("{what}: install it first (it is a system tool, not part of the sandbox)", what = crate::system::summary(c)),
    );
    error.details = std::iter::once(c.reason.clone()).chain(c.instructions.iter().cloned()).collect();
    Err(Failure::new(StatusCode::BAD_REQUEST, error))
}

#[derive(Debug)]
struct Data {
    state: BuildState,
    log: VecDeque<String>,
    dropped: usize,
    error: Option<String>,
    elf: Option<Arc<Vec<u8>>>,
    elf_name: Option<String>,
    elapsed: Option<Duration>,
}

/// One build and what followers need: its log, its state, its ELF
#[derive(Debug)]
pub struct Build {
    pub id: String,
    board: String,
    profile: String,
    fingerprint: String,
    command: String,
    started_ms: u64,
    started: Instant,
    data: Mutex<Data>,
    /// Bumped on every change (new lines, end): followers wait on it
    version: watch::Sender<u64>,
    cancel: Notify,
}

impl Build {
    fn data(&self) -> std::sync::MutexGuard<'_, Data> {
        self.data.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn bump(&self) {
        self.version.send_modify(|v| *v += 1);
    }

    pub fn status(&self) -> BuildStatus {
        let data = self.data();
        BuildStatus {
            id: self.id.clone(),
            state: data.state,
            board: self.board.clone(),
            profile: self.profile.clone(),
            fingerprint: self.fingerprint.clone(),
            command: self.command.clone(),
            started_ms: self.started_ms,
            elapsed_ms: data.elapsed.unwrap_or_else(|| self.started.elapsed()).as_millis() as u64,
            log_lines: data.log.len() + data.dropped,
            error: data.error.clone(),
            elf_name: data.elf_name.clone(),
            elf_size: data.elf.as_ref().map(|e| e.len() as u64),
        }
    }

    pub fn is_running(&self) -> bool {
        self.data().state == BuildState::Running
    }

    pub fn push_line(&self, line: &str) {
        {
            let mut data = self.data();
            // SSE carries no carriage returns
            let line = line.replace('\r', "");
            if data.log.len() >= MAX_LOG_LINES {
                data.log.pop_front();
                data.dropped += 1;
            }
            data.log.push_back(line);
        }
        self.bump();
    }

    /// The lines from number `from` on, and whether the build has finished. Line numbers count the
    /// dropped ones too
    pub fn lines_from(&self, from: usize) -> (Vec<String>, bool) {
        let data = self.data();
        let skip = from.saturating_sub(data.dropped);
        (data.log.iter().skip(skip).cloned().collect(), data.state.is_finished())
    }

    pub fn subscribe(&self) -> watch::Receiver<u64> {
        self.version.subscribe()
    }

    pub fn elf(&self) -> Option<(String, Arc<Vec<u8>>)> {
        let data = self.data();
        Some((data.elf_name.clone()?, data.elf.clone()?))
    }

    /// Asks the build to stop (it ends as cancelled)
    pub fn cancel(&self) {
        self.cancel.notify_one();
    }

    fn finish(&self, state: BuildState, error: Option<String>, elf: Option<(String, Vec<u8>)>) {
        let elapsed = self.started.elapsed();
        let summary = match (&state, &error, &elf) {
            (BuildState::Succeeded, _, Some((name, bytes))) => {
                format!("Built {name} ({} bytes) in {:.1} s", bytes.len(), elapsed.as_secs_f64())
            }
            (BuildState::Cancelled, _, _) => format!("Cancelled after {:.1} s", elapsed.as_secs_f64()),
            (_, Some(error), _) => format!("Failed after {:.1} s: {error}", elapsed.as_secs_f64()),
            _ => format!("Failed after {:.1} s", elapsed.as_secs_f64()),
        };
        self.push_line(&summary);
        {
            let mut data = self.data();
            data.state = state;
            data.error = error;
            data.elapsed = Some(elapsed);
            if let Some((name, bytes)) = elf {
                data.elf_name = Some(name);
                data.elf = Some(Arc::new(bytes));
            }
        }
        self.bump();
    }
}

/// The builds of this run of the helper
#[derive(Debug)]
pub struct Registry {
    builds: Mutex<VecDeque<Arc<Build>>>,
    /// Distinguishes the ids of this run from those of an earlier one
    session: String,
    counter: AtomicU64,
}

impl Default for Registry {
    fn default() -> Self {
        Registry {
            builds: Mutex::new(VecDeque::new()),
            session: crate::security::new_token()[..6].to_string(),
            counter: AtomicU64::new(0),
        }
    }
}

impl Registry {
    fn builds(&self) -> std::sync::MutexGuard<'_, VecDeque<Arc<Build>>> {
        self.builds.lock().unwrap_or_else(|e| e.into_inner())
    }

    pub fn get(&self, id: &str) -> Option<Arc<Build>> {
        self.builds().iter().find(|b| b.id == id).cloned()
    }

    pub fn running(&self) -> Option<Arc<Build>> {
        self.builds().iter().find(|b| b.is_running()).cloned()
    }

    /// Forgets a finished build
    pub fn remove(&self, id: &str) -> Option<Arc<Build>> {
        let mut builds = self.builds();
        let index = builds.iter().position(|b| b.id == id && !b.is_running())?;
        builds.remove(index)
    }

    /// Starts a build, unless one is running (`Err` with it)
    pub fn start(
        &self,
        cargo_program: &std::ffi::OsStr,
        plan: Plan,
        sandbox: Option<Arc<Sandbox>>,
    ) -> Result<Arc<Build>, Arc<Build>> {
        let build = {
            let mut builds = self.builds();
            if let Some(running) = builds.iter().find(|b| b.is_running()) {
                return Err(running.clone());
            }
            let n = self.counter.fetch_add(1, Ordering::Relaxed) + 1;
            let build = Arc::new(Build {
                id: format!("{}-{n}", self.session),
                board: plan.board.clone(),
                profile: plan.spec.profile.clone(),
                fingerprint: plan.spec.fingerprint(),
                command: plan.command_line.clone(),
                started_ms: SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_millis() as u64).unwrap_or(0),
                started: Instant::now(),
                data: Mutex::new(Data {
                    state: BuildState::Running,
                    log: VecDeque::new(),
                    dropped: 0,
                    error: None,
                    elf: None,
                    elf_name: None,
                    elapsed: None,
                }),
                version: watch::Sender::new(0),
                cancel: Notify::new(),
            });
            builds.push_back(build.clone());
            while builds.len() > MAX_BUILDS {
                match builds.iter().position(|b| !b.is_running()) {
                    Some(oldest) => drop(builds.remove(oldest)),
                    None => break,
                }
            }
            build
        };
        if let Some(sandbox) = &sandbox {
            build.push_line(&format!("Tools from the sandbox {}", sandbox.root().display()));
        }
        build.push_line(&format!("$ cd {}", plan.dir.display()));
        build.push_line(&format!("$ CARGO_TARGET_DIR={} {}", plan.target_dir.display(), plan.command_line));
        for note in &plan.notes {
            build.push_line(note);
        }
        tokio::spawn(run(build.clone(), cargo_program.to_os_string(), plan, sandbox));
        Ok(build)
    }

    /// Cancels the running build and waits (a little) for it to stop
    pub async fn shutdown(&self) {
        if let Some(build) = self.running() {
            build.cancel();
            let mut rx = build.subscribe();
            let _ = tokio::time::timeout(Duration::from_secs(8), async {
                while build.is_running() {
                    if rx.changed().await.is_err() {
                        break;
                    }
                }
            })
            .await;
        }
    }
}

/// Stops cargo and the compilers it started (they share its process group)
fn terminate(child: &mut Child, kill: bool) {
    #[cfg(unix)]
    if let Some(pid) = child.id() {
        let signal = if kill { libc::SIGKILL } else { libc::SIGTERM };
        // SAFETY: a plain system call on the group of our own child
        unsafe {
            libc::killpg(pid as libc::pid_t, signal);
        }
        return;
    }
    let _ = kill;
    let _ = child.start_kill();
}

/// Installs what the build lacks in the sandbox (after any installation running), in the log.
/// `Ok(false)` when the build was cancelled meanwhile
async fn prepare(build: &Arc<Build>, sandbox: &Arc<Sandbox>, plan: &Plan) -> Result<bool, String> {
    let log: Log = {
        let build = build.clone();
        Arc::new(move |line: &str| build.push_line(line))
    };
    let work = async {
        let lock = sandbox.lock.clone();
        let guard = match lock.clone().try_lock_owned() {
            Ok(guard) => guard,
            Err(_) => {
                log("[sandbox] waiting for the installation running to finish");
                lock.lock_owned().await
            }
        };
        let (sandbox, dir, target) = (sandbox.clone(), plan.dir.clone(), plan.target.clone());
        // The guard goes with the work: a cancelled build does not free the sandbox before it ends
        tokio::task::spawn_blocking(move || {
            let _guard = guard;
            sandbox.prepare_build(&dir, &target, &log)
        })
        .await
        .map_err(|e| e.to_string())?
    };
    tokio::select! {
        result = work => result.map(|_| true),
        _ = build.cancel.notified() => Ok(false),
    }
}

async fn run(build: Arc<Build>, cargo_program: std::ffi::OsString, plan: Plan, sandbox: Option<Arc<Sandbox>>) {
    if let Some(sandbox) = &sandbox {
        match prepare(&build, sandbox, &plan).await {
            Ok(true) => {}
            Ok(false) => return build.finish(BuildState::Cancelled, None, None),
            Err(e) => return build.finish(BuildState::Failed, Some(e), None),
        }
    }
    let mut command = Command::new(&cargo_program);
    command
        .current_dir(&plan.dir)
        .args(&plan.args)
        .args(["--message-format=json-render-diagnostics", "--color", "never"]);
    for var in cargo::inherited_vars() {
        command.env_remove(var);
    }
    if let Some(sandbox) = &sandbox {
        command.envs(sandbox.env_vars());
    }
    command
        .env("CARGO_TARGET_DIR", &plan.target_dir)
        .env("CARGO_TERM_PROGRESS_WHEN", "never")
        .envs(&plan.env)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .kill_on_drop(true);
    #[cfg(unix)]
    command.process_group(0);

    let mut child = match command.spawn() {
        Ok(child) => child,
        Err(e) => {
            build.finish(BuildState::Failed, Some(format!("cannot run cargo: {e}")), None);
            return;
        }
    };

    // stdout: cargo's JSON messages (the ELF path); stderr: progress and rendered diagnostics
    let stdout = child.stdout.take().map(|out| {
        let build = build.clone();
        tokio::spawn(async move {
            let mut elf = None;
            let mut lines = BufReader::new(out).lines();
            while let Ok(Some(line)) = lines.next_line().await {
                match serde_json::from_str::<serde_json::Value>(&line) {
                    Ok(message) => {
                        if message["reason"] == "compiler-artifact"
                            && message["target"]["name"] == "printhor"
                            && let Some(path) = message["executable"].as_str()
                        {
                            elf = Some(PathBuf::from(path));
                        }
                    }
                    Err(_) => build.push_line(&line),
                }
            }
            elf
        })
    });
    let stderr = child.stderr.take().map(|err| {
        let build = build.clone();
        tokio::spawn(async move {
            let mut lines = BufReader::new(err).lines();
            let mut text = String::new();
            while let Ok(Some(line)) = lines.next_line().await {
                build.push_line(&line);
                if text.len() < 1 << 20 {
                    text.push_str(&line);
                    text.push('\n');
                }
            }
            text
        })
    });

    let cancelled = build.cancel.notified();
    tokio::pin!(cancelled);
    let exit = tokio::select! {
        status = child.wait() => Some(status),
        _ = &mut cancelled => None,
    };
    let was_cancelled = exit.is_none();
    let exit = match exit {
        Some(status) => status,
        None => {
            terminate(&mut child, false);
            match tokio::time::timeout(Duration::from_secs(5), child.wait()).await {
                Ok(status) => status,
                Err(_) => {
                    terminate(&mut child, true);
                    child.wait().await
                }
            }
        }
    };
    let grace = Duration::from_secs(5);
    let elf_path = match stdout {
        Some(task) => tokio::time::timeout(grace, task).await.ok().and_then(Result::ok).flatten(),
        None => None,
    };
    let stderr_text = match stderr {
        Some(task) => tokio::time::timeout(grace, task).await.ok().and_then(Result::ok).unwrap_or_default(),
        None => String::new(),
    };

    if was_cancelled {
        build.finish(BuildState::Cancelled, None, None);
        return;
    }
    match exit {
        Ok(status) if status.success() => {
            let path = elf_path.unwrap_or_else(|| plan.artifact.clone());
            match tokio::fs::read(&path).await {
                Ok(bytes) => {
                    let short = &build.fingerprint[..build.fingerprint.len().min(8)];
                    let name = format!("printhor-{}-{short}.elf", plan.spec.profile);
                    build.finish(BuildState::Succeeded, None, Some((name, bytes)));
                }
                Err(e) => {
                    build.finish(BuildState::Failed, Some(format!("cannot read the ELF {}: {e}", path.display())), None)
                }
            }
        }
        Ok(status) => {
            let reason = cargo::failure_summary(&stderr_text).unwrap_or_else(|| format!("cargo exited with {status}"));
            build.finish(BuildState::Failed, Some(reason), None);
        }
        Err(e) => build.finish(BuildState::Failed, Some(format!("cargo did not finish: {e}")), None),
    }
}
