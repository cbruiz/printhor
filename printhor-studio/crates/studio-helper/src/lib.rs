//! Printhor Studio local helper (phase 4 of the plan): the interim build backend of the web app.
//!
//! A small server on `127.0.0.1` that serves the catalog of the printhor checkout it sits in and
//! builds the firmware with the user's Rust toolchain: it runs `cargo build` from `printhor/` with
//! the features and the environment of a [studio_core::BuildSpec], streams the log and hands the
//! ELF back. The protocol is in [studio_core::helper]; who may call it is in [security].
//!
//! Its tools live in a [sandbox] it downloads them into (rustup, the toolchain and targets the
//! checkout needs, picotool), on Linux, macOS and Windows alike. The C compiler and linker are the
//! exception: they are installed system wide, and [system] tells the user how when they are missing.
//! The sandbox's [picotool] flashes RP2040 boards over USB; [probe_rs] (the user's) flashes the
//! boards with a debug probe.

pub mod builds;
pub mod picotool;
pub mod probe_rs;
pub mod sandbox;
pub mod security;
pub mod system;
pub mod toolchain;

use std::convert::Infallible;
use std::ffi::OsString;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};

use axum::body::{Body, Bytes};
use axum::extract::{DefaultBodyLimit, Path, Query, State};
use axum::http::{HeaderMap, HeaderValue, StatusCode, header};
use axum::response::sse::{Event, KeepAlive, Sse};
use axum::response::{IntoResponse, Response};
use axum::routing::get;
use axum::{Json, Router};
use futures_util::stream::{self, Stream, StreamExt};
use serde::Deserialize;
use studio_core::catalog::{FlashMethod, ImageFormat, Memory, UsbDevice};
use studio_core::helper::{API_VERSION, ApiError, BuildStatus, CCompiler, Health, PicotoolRun, ProbeProgress, ProbeStep, SANDBOX_PARTS, SandboxUsage};
use studio_core::i18n::{self, Lang};
use studio_core::image::{FileKind, Firmware, detect};
use studio_core::{n, t};
use studio_core::{BuildSpec, Catalog};

use crate::builds::Build;
use crate::picotool::Picotool;
use crate::sandbox::Sandbox;
use crate::toolchain::Toolchain;

#[derive(Clone, Debug)]
pub struct Config {
    /// The printhor checkout
    pub printhor_dir: PathBuf,
    /// Where the target directories of the builds go, one per board: `<sandbox>/builds/<checkout>`
    /// (`<checkout>/target/studio` without a sandbox)
    pub target_root: PathBuf,
    pub token: String,
    /// The port the helper listens on (the `Host` header must name it)
    pub port: u16,
    /// Browser origins allowed to call (normalized: `scheme://host[:port]`)
    pub allowed_origins: Vec<String>,
    /// The cargo program (tests use a stand-in; the sandbox's own proxy with a sandbox)
    pub cargo: OsString,
    /// Where the tools come from: the sandbox (installed on demand), or the system when `None`
    pub sandbox: Option<Arc<Sandbox>>,
    /// A fixed catalog (tests); `None` extracts it from the checkout on every use
    pub catalog: Option<Arc<Catalog>>,
    /// Whether a build first checks the system: the C compiler, and the board's target when there
    /// is no sandbox to install it
    pub check_targets: bool,
}

/// The origins always allowed: the development server and the hosted PWA
pub use studio_core::helper::DEFAULT_ORIGINS;

#[derive(Debug)]
pub struct AppState {
    pub config: Config,
    pub builds: builds::Registry,
    /// The C compiler, once found (looked for again while missing, so installing it is enough)
    c_compiler: Mutex<Option<CCompiler>>,
    /// Held while picotool runs: one board operation at a time
    picotool: Arc<tokio::sync::Mutex<()>>,
    /// The probe-rs flashing running: since when, its step and the share of it done
    probe_progress: Mutex<Option<(std::time::Instant, ProbeStep, Option<u8>)>>,
}

pub type Shared = Arc<AppState>;

impl AppState {
    pub fn new(config: Config) -> Shared {
        Arc::new(AppState {
            config,
            builds: builds::Registry::default(),
            c_compiler: Mutex::default(),
            picotool: Arc::default(),
            probe_progress: Mutex::default(),
        })
    }

    /// Where the probe-rs flashing is (`None`: it ended), see [Self::probe_progress]
    fn set_probe_step(&self, step: Option<(ProbeStep, Option<u8>)>) {
        let mut progress = self.probe_progress.lock().unwrap_or_else(|e| e.into_inner());
        *progress = step.map(|(step, percent)| (progress.map_or_else(std::time::Instant::now, |(since, ..)| since), step, percent));
    }

    /// How far the probe-rs flashing running is
    pub fn probe_progress(&self) -> ProbeProgress {
        match *self.probe_progress.lock().unwrap_or_else(|e| e.into_inner()) {
            Some((since, step, percent)) => {
                ProbeProgress { step: Some(step), percent, elapsed_ms: since.elapsed().as_millis() as u64 }
            }
            None => ProbeProgress::default(),
        }
    }

    /// The catalog of the checkout as it is now
    pub async fn catalog(&self) -> Result<Arc<Catalog>, Failure> {
        if let Some(catalog) = &self.config.catalog {
            return Ok(catalog.clone());
        }
        let options = studio_extract::Options::for_checkout(&self.config.printhor_dir);
        tokio::task::spawn_blocking(move || studio_extract::extract(&options))
            .await
            .map_err(|e| Failure::internal(e.to_string()))?
            .map(Arc::new)
            .map_err(|e| Failure::new(StatusCode::INTERNAL_SERVER_ERROR, ApiError::new("catalog", e.to_string())))
    }

    async fn toolchain(&self) -> Toolchain {
        let dir = self.config.printhor_dir.join("printhor");
        let sandbox = self.config.sandbox.clone();
        tokio::task::spawn_blocking(move || Toolchain::probe(&dir, sandbox.as_deref())).await.unwrap_or_default()
    }

    /// The picotool the helper runs, if it runs (not downloaded here)
    async fn picotool_version(&self) -> Option<String> {
        let sandbox = self.config.sandbox.clone();
        tokio::task::spawn_blocking(move || match sandbox {
            Some(sandbox) => sandbox.picotool().is_file().then(|| Picotool::of(&sandbox).version()).flatten(),
            None => Picotool::system().version(),
        })
        .await
        .unwrap_or_default()
    }

    /// The C compiler of the system
    pub async fn c_compiler(&self) -> CCompiler {
        if let Some(found) = self.c_compiler.lock().unwrap_or_else(|e| e.into_inner()).clone() {
            return found;
        }
        let detected = tokio::task::spawn_blocking(system::detect).await.unwrap_or_default();
        if detected.found {
            *self.c_compiler.lock().unwrap_or_else(|e| e.into_inner()) = Some(detected.clone());
        }
        detected
    }
}

/// An error answer: a status and an [ApiError] body
#[derive(Debug)]
pub struct Failure(pub StatusCode, pub Box<ApiError>);

impl Failure {
    pub fn new(status: StatusCode, error: ApiError) -> Self {
        Failure(status, Box::new(error))
    }

    pub fn internal(message: impl Into<String>) -> Self {
        Failure::new(StatusCode::INTERNAL_SERVER_ERROR, ApiError::new("internal", message))
    }

    fn not_found(id: &str) -> Self {
        Failure::new(StatusCode::NOT_FOUND, ApiError::new("not-found", format!("no build `{id}` (the helper keeps the last few)")))
    }
}

impl IntoResponse for Failure {
    fn into_response(self) -> Response {
        (self.0, Json(*self.1)).into_response()
    }
}

/// The language of the texts a request wants: `x-printhor-studio-lang` (the app sends it), else
/// `Accept-Language`, else English
pub const LANG_HEADER: &str = "x-printhor-studio-lang";

pub fn request_lang(headers: &HeaderMap) -> Lang {
    let header = |name: &str| headers.get(name).and_then(|v| v.to_str().ok());
    header(LANG_HEADER).and_then(Lang::from_code).unwrap_or_else(|| Lang::negotiate(header("accept-language")))
}

pub fn router(state: Shared) -> Router {
    Router::new()
        .route("/api/health", get(health))
        .route("/api/catalog", get(catalog))
        .route("/api/builds", axum::routing::post(start_build))
        .route("/api/builds/{id}", get(build_status).delete(delete_build))
        .route("/api/builds/{id}/log", get(build_log))
        .route("/api/builds/{id}/elf", get(build_elf))
        .route("/api/picotool/load", axum::routing::post(picotool_load).layer(DefaultBodyLimit::max(64 << 20)))
        .route("/api/picotool/reboot", axum::routing::post(picotool_reboot))
        .route("/api/probe-rs/download", axum::routing::post(probe_rs_download).layer(DefaultBodyLimit::max(64 << 20)))
        .route("/api/probe-rs/progress", get(probe_rs_progress))
        .route("/api/sandbox", get(sandbox_usage))
        .route("/api/sandbox/{part}", axum::routing::delete(clean_sandbox))
        .fallback(|| async { Failure::new(StatusCode::NOT_FOUND, ApiError::new("not-found", "no such endpoint")) })
        .layer(axum::middleware::from_fn_with_state(state.clone(), security::guard))
        .with_state(state)
}

async fn health(State(state): State<Shared>, headers: HeaderMap) -> Json<Health> {
    let lang = request_lang(&headers);
    let dir = state.config.printhor_dir.clone();
    let source = tokio::task::spawn_blocking(move || studio_extract::checkout_source(&dir).unwrap_or_default())
        .await
        .unwrap_or_default();
    let toolchain = state.toolchain().await;
    let c_compiler = if state.config.check_targets {
        let mut c = state.c_compiler().await;
        i18n::with_lang(lang, || system::explain(&mut c));
        Some(c)
    } else {
        None
    };
    Json(Health {
        api: API_VERSION,
        helper: env!("CARGO_PKG_VERSION").to_string(),
        checkout: state.config.printhor_dir.display().to_string(),
        source,
        rustc: toolchain.rustc.clone(),
        targets: toolchain.targets(),
        current: state.builds.running().map(|b| b.status()),
        c_compiler,
        sandbox: state.config.sandbox.as_ref().map(|s| s.info()),
        picotool: state.picotool_version().await,
        probe_rs: tokio::task::spawn_blocking(|| crate::probe_rs::ProbeRs::find().and_then(|p| p.version())).await.ok().flatten(),
    })
}

async fn catalog(State(state): State<Shared>) -> Result<Response, Failure> {
    let catalog = state.catalog().await?;
    let json = catalog.to_json().map_err(|e| Failure::internal(e.to_string()))?;
    Ok(([(header::CONTENT_TYPE, HeaderValue::from_static("application/json"))], json).into_response())
}

async fn start_build(State(state): State<Shared>, headers: HeaderMap, body: Bytes) -> Result<(StatusCode, Json<BuildStatus>), Failure> {
    let lang = request_lang(&headers);
    let spec: BuildSpec = serde_json::from_slice(&body).map_err(|e| {
        Failure::new(StatusCode::BAD_REQUEST, ApiError::new("invalid-spec", i18n::with_lang(lang, || t!("not a configuration: {error}", error = e))))
    })?;
    if let Some(running) = state.builds.running() {
        return Err(i18n::with_lang(lang, || busy(&running)));
    }
    let catalog = state.catalog().await?;
    let plan = i18n::with_lang(lang, || builds::plan(&state.config, &catalog, &spec))?;
    if state.config.check_targets {
        let mut c = state.c_compiler().await;
        i18n::with_lang(lang, || {
            system::explain(&mut c);
            builds::check_c_compiler(&c)
        })?;
        // The sandbox installs a missing toolchain or target as the first step of the build
        if state.config.sandbox.is_none() {
            let toolchain = state.toolchain().await;
            i18n::with_lang(lang, || builds::check_target(&toolchain, &plan.target))?;
        }
    }
    match state.builds.start(&state.config.cargo, plan, state.config.sandbox.clone()) {
        Ok(build) => Ok((StatusCode::ACCEPTED, Json(build.status()))),
        Err(running) => Err(i18n::with_lang(lang, || busy(&running))),
    }
}

fn busy(running: &Build) -> Failure {
    let mut error = ApiError::new("busy", t!("a build is running: wait for it or cancel it"));
    error.build = Some(running.status());
    Failure::new(StatusCode::CONFLICT, error)
}

async fn build_status(State(state): State<Shared>, Path(id): Path<String>) -> Result<Json<BuildStatus>, Failure> {
    let build = state.builds.get(&id).ok_or_else(|| Failure::not_found(&id))?;
    Ok(Json(build.status()))
}

/// Cancels a running build (it ends as cancelled), or forgets a finished one
async fn delete_build(State(state): State<Shared>, Path(id): Path<String>) -> Result<Json<BuildStatus>, Failure> {
    let build = state.builds.get(&id).ok_or_else(|| Failure::not_found(&id))?;
    if build.is_running() {
        build.cancel();
    } else {
        state.builds.remove(&id);
    }
    Ok(Json(build.status()))
}

async fn build_elf(State(state): State<Shared>, Path(id): Path<String>) -> Result<Response, Failure> {
    let build = state.builds.get(&id).ok_or_else(|| Failure::not_found(&id))?;
    let Some((name, bytes)) = build.elf() else {
        return Err(Failure::new(StatusCode::CONFLICT, ApiError::new("not-ready", "this build has no firmware (not finished, or failed)")));
    };
    let disposition = HeaderValue::from_str(&format!("attachment; filename=\"{name}\"")).map_err(|e| Failure::internal(e.to_string()))?;
    Ok((
        [(header::CONTENT_TYPE, HeaderValue::from_static("application/octet-stream")), (header::CONTENT_DISPOSITION, disposition)],
        Body::from(bytes.as_ref().clone()),
    )
        .into_response())
}

#[derive(Debug, Deserialize)]
struct LogQuery {
    /// The first line wanted (to resume after a lost connection)
    from: Option<usize>,
}

enum Phase {
    Start,
    Lines,
    Done,
}

/// The log as server-sent events: the status, every line from `from` on as it comes, the final
/// status, then the end of the stream
async fn build_log(
    State(state): State<Shared>,
    Path(id): Path<String>,
    Query(query): Query<LogQuery>,
) -> Result<Sse<impl Stream<Item = Result<Event, Infallible>>>, Failure> {
    let build = state.builds.get(&id).ok_or_else(|| Failure::not_found(&id))?;
    let rx = build.subscribe();
    let status_event = |build: &Build| {
        Event::default().event("status").json_data(build.status()).unwrap_or_else(|_| Event::default().event("status"))
    };
    let events = stream::unfold((build, rx, query.from.unwrap_or(0), Phase::Start), move |(build, mut rx, next, phase)| async move {
        match phase {
            Phase::Start => {
                let first = vec![status_event(&build)];
                Some((first, (build, rx, next, Phase::Lines)))
            }
            Phase::Lines => loop {
                // Seen before reading: a line added after this wakes the wait below
                rx.borrow_and_update();
                let (lines, finished) = build.lines_from(next);
                if !lines.is_empty() {
                    let count = lines.len();
                    let events = lines.into_iter().map(|l| Event::default().event("line").data(l)).collect();
                    return Some((events, (build, rx, next + count, Phase::Lines)));
                }
                if finished {
                    let last = vec![status_event(&build)];
                    return Some((last, (build, rx, next, Phase::Done)));
                }
                if rx.changed().await.is_err() {
                    let last = vec![status_event(&build)];
                    return Some((last, (build, rx, next, Phase::Done)));
                }
            },
            Phase::Done => None,
        }
    })
    .flat_map(|events: Vec<Event>| stream::iter(events.into_iter().map(Ok)));
    Ok(Sse::new(events).keep_alive(KeepAlive::default()))
}

fn sandbox_of(state: &AppState) -> Result<Arc<Sandbox>, Failure> {
    state.config.sandbox.clone().ok_or_else(|| {
        Failure::new(StatusCode::NOT_FOUND, ApiError::new("no-sandbox", "this helper uses the tools of the system (--system-toolchain): it has no sandbox"))
    })
}

/// The disk space of the sandbox and of each part
async fn sandbox_usage(State(state): State<Shared>, headers: HeaderMap) -> Result<Json<SandboxUsage>, Failure> {
    let lang = request_lang(&headers);
    let sandbox = sandbox_of(&state)?;
    let usage = tokio::task::spawn_blocking(move || i18n::with_lang(lang, || sandbox.usage())).await.map_err(|e| Failure::internal(e.to_string()))?;
    Ok(Json(usage))
}

/// Empties a part of the sandbox, unless a build or an installation runs
async fn clean_sandbox(State(state): State<Shared>, headers: HeaderMap, Path(part): Path<String>) -> Result<Json<SandboxUsage>, Failure> {
    let lang = request_lang(&headers);
    let sandbox = sandbox_of(&state)?;
    if !SANDBOX_PARTS.contains(&part.as_str()) {
        return Err(Failure::new(
            StatusCode::BAD_REQUEST,
            ApiError::new("not-found", i18n::with_lang(lang, || t!("no part `{part}` in the sandbox (one of {parts})", part = part, parts = SANDBOX_PARTS.join(", ")))),
        ));
    }
    if let Some(running) = state.builds.running() {
        let mut error = ApiError::new("busy", i18n::with_lang(lang, || t!("a build is running: wait for it or cancel it before cleaning")));
        error.build = Some(running.status());
        return Err(Failure::new(StatusCode::CONFLICT, error));
    }
    // Held while cleaning: a build started meanwhile waits for it
    let Ok(guard) = sandbox.lock.clone().try_lock_owned() else {
        return Err(Failure::new(
            StatusCode::CONFLICT,
            ApiError::new("busy", i18n::with_lang(lang, || t!("the helper is installing tools in the sandbox: try again when it ends"))),
        ));
    };
    tokio::task::spawn_blocking(move || {
        let _guard = guard;
        i18n::with_lang(lang, || {
            sandbox.clean(&part)?;
            Ok::<_, String>(sandbox.usage())
        })
    })
    .await
    .map_err(|e| Failure::internal(e.to_string()))?
    .map(Json)
    .map_err(Failure::internal)
}

#[derive(Debug, Deserialize)]
struct BoardQuery {
    board: String,
}

/// The USB device of an RP2040 board of the catalog (what picotool reboots)
/// An RP2040 board of the catalog: its USB device (to reboot it into BOOTSEL) and its memory
async fn rp2040_board(state: &AppState, id: &str, lang: Lang) -> Result<(Option<UsbDevice>, Memory), Failure> {
    let catalog = state.catalog().await?;
    let invalid = |message: String| Failure::new(StatusCode::BAD_REQUEST, ApiError::new("invalid-spec", message));
    let text = |f: &dyn Fn() -> String| i18n::with_lang(lang, f);
    let board = catalog.board(id).ok_or_else(|| invalid(text(&|| t!("no board `{id}` in the checkout", id = id))))?;
    let uf2 = board.flash.iter().any(|m| matches!(m, FlashMethod::MassStorage { format: ImageFormat::Uf2 { .. }, .. }));
    if !uf2 {
        return Err(invalid(text(&|| t!("picotool flashes RP2040 boards; the {board} ({mcu}) is not one", board = board.label, mcu = board.mcu))));
    }
    Ok((board.usb, board.memory))
}

/// The firmware a board operation takes: the ELF of a build, or a raw binary (a published build:
/// no ELF) placed at the application base of the board, checked against it (its vector table
/// there). `Some(base)` for a binary
fn firmware_image(body: &[u8], memory: &Memory, lang: Lang) -> Result<Option<u32>, Failure> {
    let invalid = |message: String| Failure::new(StatusCode::BAD_REQUEST, ApiError::new("invalid-spec", message));
    match detect(body) {
        FileKind::Elf => Ok(None),
        FileKind::Bin => Firmware::from_bin(body, memory, None).map(|_| Some(memory.app_base())).map_err(|e| {
            invalid(i18n::with_lang(lang, || t!("Not a firmware for this board: {error}", error = e.to_string())))
        }),
        FileKind::Uf2 => Err(invalid(i18n::with_lang(lang, || t!("send the firmware ELF or its BIN image (not a UF2 image)")))),
    }
}

/// Where a firmware is written for a board operation (removed after it): `.elf` or `.bin`
fn flash_file(state: &AppState, bin: bool) -> PathBuf {
    let dir = match &state.config.sandbox {
        Some(sandbox) => sandbox.root().join("downloads"),
        None => std::env::temp_dir(),
    };
    let _ = std::fs::create_dir_all(&dir);
    dir.join(format!("printhor-studio-flash-{}.{}", &security::new_token()[..8], if bin { "bin" } else { "elf" }))
}

/// Runs a picotool operation: downloads picotool into the sandbox first if needed, one operation
/// at a time, its output logged (in the answer and in the terminal)
async fn run_picotool(
    state: &AppState,
    lang: Lang,
    done: &'static str,
    operation: impl FnOnce(&Picotool, &crate::sandbox::Log) -> Result<(), String> + Send + 'static,
) -> Result<Json<PicotoolRun>, Failure> {
    let Ok(running) = state.picotool.clone().try_lock_owned() else {
        return Err(Failure::new(StatusCode::CONFLICT, ApiError::new("busy", i18n::with_lang(lang, || t!("picotool is already working on a board: wait for it")))));
    };
    let sandbox = state.config.sandbox.clone();
    // Downloading picotool waits for any installation running (not needed once it is there)
    let sandbox_guard = match &sandbox {
        Some(sandbox) if !sandbox.picotool().is_file() => Some(sandbox.lock.clone().lock_owned().await),
        _ => None,
    };
    let lines = Arc::new(Mutex::new(Vec::<String>::new()));
    let log: crate::sandbox::Log = {
        let lines = lines.clone();
        Arc::new(move |line: &str| {
            println!("  [picotool] {line}");
            lines.lock().unwrap_or_else(|e| e.into_inner()).push(line.to_string());
        })
    };
    let result = tokio::task::spawn_blocking(move || i18n::with_lang(lang, || {
        let _running = running;
        let picotool = match &sandbox {
            Some(sandbox) => {
                // Only while downloading: builds may install meanwhile otherwise
                let _guard = sandbox_guard;
                sandbox.ensure_picotool(&log)?;
                Picotool::of(sandbox)
            }
            None => {
                let picotool = Picotool::system();
                if picotool.version().is_none() {
                    return Err(t!("picotool is not in PATH (the helper runs with --system-toolchain): install it, or \
                                start the helper without that option to use its sandbox"));
                }
                picotool
            }
        };
        operation(&picotool, &log)
    }))
    .await
    .map_err(|e| Failure::internal(e.to_string()))?;
    let log = std::mem::take(&mut *lines.lock().unwrap_or_else(|e| e.into_inner()));
    Ok(Json(match result {
        Ok(()) => PicotoolRun { ok: true, message: i18n::with_lang(lang, || i18n::tr(done)), log },
        Err(message) => PicotoolRun { ok: false, message, log },
    }))
}

/// Writes a firmware (its ELF, or the binary of a published build) into an RP2040 board over USB,
/// verifies it and starts it
async fn picotool_load(
    State(state): State<Shared>,
    headers: HeaderMap,
    Query(query): Query<BoardQuery>,
    body: Bytes,
) -> Result<Json<PicotoolRun>, Failure> {
    let lang = request_lang(&headers);
    let (usb, memory) = rp2040_board(&state, &query.board, lang).await?;
    let bin_base = firmware_image(&body, &memory, lang)?;
    let image = flash_file(&state, bin_base.is_some());
    tokio::fs::write(&image, &body).await.map_err(|e| Failure::internal(format!("cannot write {}: {e}", image.display())))?;
    let file = image.clone();
    let run = run_picotool(&state, lang, n!("Flashed: the board runs the new firmware."), move |picotool, log| {
        picotool.load(&file, bin_base, usb, log)
    })
    .await;
    let _ = tokio::fs::remove_file(&image).await;
    run
}

/// Writes a firmware (its ELF, or the binary of a published build) into a board through a debug
/// probe (probe-rs), verifies it and starts it. One board operation at a time (shared with picotool)
async fn probe_rs_download(
    State(state): State<Shared>,
    headers: HeaderMap,
    Query(query): Query<BoardQuery>,
    body: Bytes,
) -> Result<Json<PicotoolRun>, Failure> {
    let lang = request_lang(&headers);
    let text = |f: &dyn Fn() -> String| i18n::with_lang(lang, f);
    let invalid = |message: String| Failure::new(StatusCode::BAD_REQUEST, ApiError::new("invalid-spec", message));
    let catalog = state.catalog().await?;
    let board = catalog.board(&query.board).ok_or_else(|| invalid(text(&|| t!("no board `{id}` in the checkout", id = query.board.clone()))))?;
    let Some(chip) = board.flash.iter().find_map(|m| match m {
        FlashMethod::Probe { chip, .. } => Some(chip.clone()),
        _ => None,
    }) else {
        return Err(invalid(text(&|| t!("the {board} is not flashed through a debug probe", board = board.label.clone()))));
    };
    let bin_base = firmware_image(&body, &board.memory, lang)?;
    let Ok(running) = state.picotool.clone().try_lock_owned() else {
        return Err(Failure::new(StatusCode::CONFLICT, ApiError::new("busy", text(&|| t!("another board operation is running: wait for it")))));
    };
    let image = flash_file(&state, bin_base.is_some());
    tokio::fs::write(&image, &body).await.map_err(|e| Failure::internal(format!("cannot write {}: {e}", image.display())))?;
    let lines = Arc::new(Mutex::new(Vec::<String>::new()));
    let log: crate::sandbox::Log = {
        let lines = lines.clone();
        Arc::new(move |line: &str| {
            println!("  [probe-rs] {line}");
            lines.lock().unwrap_or_else(|e| e.into_inner()).push(line.to_string());
        })
    };
    let file = image.clone();
    state.set_probe_step(Some((ProbeStep::Connecting, None)));
    let progress = state.clone();
    let result = tokio::task::spawn_blocking(move || i18n::with_lang(lang, || {
        let _running = running;
        let probe_rs = crate::probe_rs::ProbeRs::find().ok_or_else(crate::probe_rs::install_hint)?;
        probe_rs.download(&chip, &file, bin_base, &log, &|step, percent| progress.set_probe_step(Some((step, percent))))
    }))
    .await;
    state.set_probe_step(None);
    let result = result.map_err(|e| Failure::internal(e.to_string()))?;
    let _ = tokio::fs::remove_file(&image).await;
    let log = std::mem::take(&mut *lines.lock().unwrap_or_else(|e| e.into_inner()));
    Ok(Json(match result {
        Ok(()) => PicotoolRun { ok: true, message: text(&|| t!("Flashed: the board runs the new firmware.")), log },
        Err(message) => PicotoolRun { ok: false, message, log },
    }))
}

/// How far the probe-rs flashing running is (polled by the web app while it flashes)
async fn probe_rs_progress(State(state): State<Shared>) -> Json<ProbeProgress> {
    Json(state.probe_progress())
}

/// Reboots a running printhor (RP2040) into BOOTSEL mode
async fn picotool_reboot(
    State(state): State<Shared>,
    headers: HeaderMap,
    Query(query): Query<BoardQuery>,
) -> Result<Json<PicotoolRun>, Failure> {
    let lang = request_lang(&headers);
    let (usb, _) = rp2040_board(&state, &query.board, lang).await?;
    let Some(usb) = usb else {
        return Err(Failure::new(
            StatusCode::BAD_REQUEST,
            ApiError::new("invalid-spec", i18n::with_lang(lang, || t!("this board has no USB device to reboot"))),
        ));
    };
    run_picotool(&state, lang, n!("The board is in BOOTSEL mode (its RPI-RP2 drive appears)."), move |picotool, log| {
        picotool.reboot_to_bootsel(usb, log)
    })
    .await
}
