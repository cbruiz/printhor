//! The local helper (`studio-helper`, phase 4): a program on this computer that builds the firmware
//! with the user's Rust toolchain. This module keeps the connection (address, token, what the
//! helper offers), swaps in the catalog of the helper's checkout, starts and cancels builds,
//! follows their log as it comes, and hands the built ELF to the Flash step.
//!
//! The helper downloads its tools into a sandbox (the Rust toolchain, the board targets, picotool)
//! and installs what a build lacks as its first step; the card shows the disk space the sandbox
//! takes and empties its parts. The system C compiler is the exception: when it is missing, the card
//! says why a build needs it and how to install it.
//!
//! The protocol is in `studio_core::helper`. The helper answers only to the token it printed at
//! start-up and to the origins it allows (the development server by default).

use leptos::prelude::*;
use leptos::task::spawn_local;
use std::sync::Arc;
use std::time::Duration;
use studio_core::Catalog;
use studio_core::helper::{
    API_VERSION, ApiError, BuildState, BuildStatus, CCompiler, DEFAULT_ORIGINS, DEFAULT_PORT, Health, PicotoolRun, ProbeProgress, SandboxUsage,
    human_size, target_install_command,
};
use studio_core::validate;

use crate::app::{LoadedFile, Studio, use_studio};
use crate::route::{Route, Step};
use crate::{glue, storage};

/// Lines kept in the log view
const MAX_LINES: usize = 20_000;


fn default_address() -> String {
    format!("http://127.0.0.1:{DEFAULT_PORT}")
}

/// The state of the connection
#[derive(Clone, Debug, PartialEq)]
pub enum Link {
    /// Not tried yet
    Idle,
    Connecting,
    Connected(Arc<Health>),
    /// It answered, but the token is missing or wrong
    NeedsToken(String),
    /// It refused this page (its address is not allowed), or speaks another protocol version
    Refused(String),
    /// Nothing answered
    Unreachable(String),
}

/// The helper's state, part of [Studio] (signals: cheap to copy)
#[derive(Clone, Copy)]
pub struct Helper {
    pub address: RwSignal<String>,
    pub token: RwSignal<String>,
    pub link: RwSignal<Link>,
    /// Whether the catalog in use is the helper's, and what to say about it
    pub catalog_note: RwSignal<Option<(bool, String)>>,
    /// The build shown (running or the last one)
    pub build: RwSignal<Option<BuildStatus>>,
    pub log: RwSignal<Vec<String>>,
    /// Why the helper refused the last build request
    pub refusal: RwSignal<Option<ApiError>>,
    /// The disk space of the sandbox, once measured
    pub usage: RwSignal<Option<SandboxUsage>>,
    /// The part being emptied, or `"measure"` while measuring
    pub sandbox_busy: RwSignal<Option<String>>,
    /// What the last measure or cleaning said
    pub sandbox_note: RwSignal<Option<(bool, String)>>,
    /// The picotool operation running (`load`, `reboot`)
    pub picotool_busy: RwSignal<Option<&'static str>>,
    /// The last picotool run
    pub picotool_run: RwSignal<Option<PicotoolRun>>,
    /// probe-rs is flashing a board
    pub probe_busy: RwSignal<bool>,
    /// How far the probe-rs flashing is, while it runs (a helper that does not tell it: `None`)
    pub probe_progress: RwSignal<Option<ProbeProgress>>,
    /// The last probe-rs run
    pub probe_run: RwSignal<Option<PicotoolRun>>,
    /// Log lines received for the build shown (where a lost stream resumes)
    seen: StoredValue<usize>,
    /// The current log stream: callbacks of older ones are ignored
    generation: StoredValue<u32>,
    stop: StoredValue<Option<js_sys::Function>, LocalStorage>,
}

impl Helper {
    pub fn new() -> Self {
        let (address, token) = storage::load_helper();
        Helper {
            address: RwSignal::new(if address.is_empty() { default_address() } else { address }),
            token: RwSignal::new(token),
            link: RwSignal::new(Link::Idle),
            catalog_note: RwSignal::new(None),
            build: RwSignal::new(None),
            log: RwSignal::new(Vec::new()),
            refusal: RwSignal::new(None),
            usage: RwSignal::new(None),
            sandbox_busy: RwSignal::new(None),
            sandbox_note: RwSignal::new(None),
            picotool_busy: RwSignal::new(None),
            picotool_run: RwSignal::new(None),
            probe_busy: RwSignal::new(false),
            probe_progress: RwSignal::new(None),
            probe_run: RwSignal::new(None),
            seen: StoredValue::new(0),
            generation: StoredValue::new(0),
            stop: StoredValue::new_local(None),
        }
    }

    pub fn health(&self) -> Option<Arc<Health>> {
        self.link.with(|l| match l {
            Link::Connected(h) => Some(h.clone()),
            _ => None,
        })
    }

    pub fn is_connected(&self) -> bool {
        self.link.with(|l| matches!(l, Link::Connected(_)))
    }

    pub fn is_building(&self) -> bool {
        self.build.with(|b| b.as_ref().is_some_and(|b| b.state == BuildState::Running))
    }

    fn url(&self, path: &str) -> String {
        format!("{}{path}", self.address.get_untracked().trim().trim_end_matches('/'))
    }

    fn token_now(&self) -> String {
        self.token.get_untracked().trim().to_string()
    }

    fn stop_stream(&self) {
        self.generation.update_value(|g| *g += 1);
        if let Some(stop) = self.stop.get_value() {
            let _ = stop.call0(&wasm_bindgen::JsValue::NULL);
        }
        self.stop.set_value(None);
    }
}

impl Default for Helper {
    fn default() -> Self {
        Self::new()
    }
}

/// What to say when nothing answers
fn unreachable_message(address: &str, error: &str) -> String {
    t!("Nothing answers at {address} ({error}). Is the helper running?", address = address, error = error)
}

/// How to get a checkout for the helper (the hosted app follows the newest release branch)
const CLONE_COMMAND: &str = "git clone --recursive https://github.com/cbruiz/printhor";

/// What to say when nothing answers, for a hosted page whose browser may block the local network
async fn unreachable_reason(address: &str, error: &str) -> String {
    if !glue::page_is_local() && glue::local_network_permission().await.as_string().as_deref() == Some("denied") {
        return t!(
            "Your browser does not let this page reach the local network, where the helper runs ({address}). Allow “Local network access” in the settings of this site, then connect again.",
            address = address
        );
    }
    unreachable_message(address, error)
}

/// The command that starts the helper for this page
pub fn start_command() -> String {
    let origin = glue::page_origin();
    if DEFAULT_ORIGINS.contains(&origin.as_str()) || origin == "null" {
        "cargo run --release -p studio-helper".to_string()
    } else {
        format!("cargo run --release -p studio-helper -- --allow-origin {origin}")
    }
}

fn api_error(status: u16, body: &str) -> ApiError {
    serde_json::from_str(body).unwrap_or_else(|_| ApiError::new("internal", format!("HTTP {status}: {body}")))
}

/// Connects (or reconnects): checks the token, reads what the helper offers, loads the catalog of
/// its checkout, and follows the build it is running. `quiet` (start-up): without a token, nothing
pub async fn connect(studio: Studio, quiet: bool) {
    let helper = studio.helper;
    let token = helper.token_now();
    if token.is_empty() {
        if !quiet {
            helper.link.set(Link::NeedsToken(t!("Paste the token the helper printed when it started.")));
        }
        return;
    }
    let address = helper.address.get_untracked();
    helper.link.set(Link::Connecting);
    let reply = match glue::helper_request(&helper.url("/api/health"), "GET", &token, None).await {
        Ok(reply) => reply,
        Err(error) => {
            helper.link.set(Link::Unreachable(unreachable_reason(&address, &error).await));
            return;
        }
    };
    if reply.status != 200 {
        let error = api_error(reply.status, &reply.body);
        helper.link.set(match error.code.as_str() {
            "token" => Link::NeedsToken(t!("The helper refused the token ({message}).", message = error.message)),
            _ => Link::Refused(error.message),
        });
        return;
    }
    let health: Health = match serde_json::from_str(&reply.body) {
        Ok(h) => h,
        Err(error) => {
            helper.link.set(Link::Refused(t!("Not a Printhor Studio helper ({error}).", error = error)));
            return;
        }
    };
    // The hosted app follows main, the helper the user's checkout: say which one to update
    if health.api < API_VERSION {
        helper.link.set(Link::Refused(t!(
            "This helper is older than the app (protocol {theirs}, the app needs {ours}): update your printhor checkout (git pull) and restart the helper.",
            theirs = health.api,
            ours = API_VERSION
        )));
        return;
    }
    if health.api > API_VERSION {
        helper.link.set(Link::Refused(t!(
            "This helper is newer than the app (protocol {theirs}, the app speaks {ours}): reload the app to update it, or use the app of the same version as your checkout.",
            theirs = health.api,
            ours = API_VERSION
        )));
        return;
    }
    storage::store_helper(&address, &token);
    let current = health.current.clone();
    helper.link.set(Link::Connected(Arc::new(health)));
    load_catalog(studio, &token).await;

    // A build running there (started before a reload, or by another tab): follow it
    if let Some(current) = current {
        let same = helper.build.with_untracked(|b| b.as_ref().is_some_and(|b| b.id == current.id));
        if !same {
            helper.log.set(Vec::new());
            helper.seen.set_value(0);
        }
        helper.build.set(Some(current.clone()));
        follow(studio, &current.id);
    } else if let Some(id) = helper.build.with_untracked(|b| b.as_ref().filter(|b| b.state == BuildState::Running).map(|b| b.id.clone())) {
        // The build shown ended while the stream was down: its final state, and its firmware
        let url = helper.url(&format!("/api/builds/{id}"));
        if let Ok(reply) = glue::helper_request(&url, "GET", &token, None).await
            && reply.status == 200
            && let Ok(status) = serde_json::from_str::<BuildStatus>(&reply.body)
        {
            let succeeded = status.state == BuildState::Succeeded;
            helper.build.set(Some(status));
            if succeeded {
                fetch_elf(studio).await;
            }
        } else {
            helper.build.update(|b| {
                if let Some(b) = b {
                    b.state = BuildState::Failed;
                    b.error = Some(t!("The helper no longer knows this build (it was restarted)."));
                }
            });
        }
    }
}

/// Forgets the connection (and the token, so it does not reconnect on the next start)
pub fn disconnect(studio: Studio) {
    let helper = studio.helper;
    helper.stop_stream();
    helper.link.set(Link::Idle);
    helper.token.set(String::new());
    storage::store_helper("", "");
}

/// The catalog of the helper's checkout replaces the bundled one, unless it cannot resolve the
/// configuration being edited
async fn load_catalog(studio: Studio, token: &str) {
    let helper = studio.helper;
    let catalog = match glue::helper_request(&helper.url("/api/catalog"), "GET", token, None).await {
        Ok(reply) if reply.status == 200 => Catalog::from_json(&reply.body).map_err(|e| e.to_string()),
        Ok(reply) => Err(api_error(reply.status, &reply.body).message),
        Err(error) => Err(error),
    };
    match catalog {
        // A helper built before the catalog of this app: it resolves the configurations (and builds
        // them) with its older logic
        Ok(catalog) if catalog.schema < studio_core::catalog::CATALOG_SCHEMA => helper.catalog_note.set(Some((
            false,
            t!(
                "The helper is older than this app (catalog version {theirs}, this app reads {ours}): it would build \
                 these configurations as before (an SD card always on SPI, without the latest board fixes). Rebuild \
                 and restart it (`cargo run --release -p studio-helper`); meanwhile the app keeps its own catalog.",
                theirs = catalog.schema,
                ours = studio_core::catalog::CATALOG_SCHEMA
            ),
        ))),
        Ok(catalog) => {
            studio.adapt_spec(&catalog);
            let mismatch = studio
                .spec
                .with_untracked(|s| s.as_ref().and_then(|s| s.resolve(&catalog).err().map(|e| e.to_string())));
            match mismatch {
                Some(error) => helper.catalog_note.set(Some((
                    false,
                    t!(
                        "The helper's checkout does not know this configuration ({error}): the app keeps its own \
                         catalog, and the build will likely fail.",
                        error = error
                    ),
                ))),
                None => {
                    studio.catalog.set(Some(Arc::new(catalog)));
                    helper.catalog_note.set(Some((true, t!("Boards, features and parameters come from the helper's checkout."))));
                }
            }
        }
        Err(error) => helper.catalog_note.set(Some((false, t!("Could not read the helper's catalog: {error}", error = error)))),
    }
}

/// Sends the configuration to build
pub fn start_build(studio: Studio) {
    let helper = studio.helper;
    let Some(spec) = studio.spec.get_untracked() else { return };
    helper.refusal.set(None);
    spawn_local(async move {
        let token = helper.token_now();
        match glue::helper_request(&helper.url("/api/builds"), "POST", &token, Some(spec.to_json())).await {
            Err(error) => helper.link.set(Link::Unreachable(unreachable_message(&helper.address.get_untracked(), &error))),
            Ok(reply) if reply.status == 202 => match serde_json::from_str::<BuildStatus>(&reply.body) {
                Ok(status) => {
                    helper.stop_stream();
                    helper.log.set(Vec::new());
                    helper.seen.set_value(0);
                    let id = status.id.clone();
                    helper.build.set(Some(status));
                    follow(studio, &id);
                }
                Err(error) => helper.refusal.set(Some(ApiError::new("internal", error.to_string()))),
            },
            Ok(reply) => {
                let error = api_error(reply.status, &reply.body);
                match error.code.as_str() {
                    "token" => helper.link.set(Link::NeedsToken(error.message.clone())),
                    // Another build runs (another tab): show it
                    "busy" => {
                        if let Some(running) = error.build.clone()
                            && helper.build.with_untracked(|b| b.as_ref().is_none_or(|b| b.id != running.id))
                        {
                            helper.stop_stream();
                            helper.log.set(Vec::new());
                            helper.seen.set_value(0);
                            let id = running.id.clone();
                            helper.build.set(Some(running));
                            follow(studio, &id);
                        }
                    }
                    _ => {}
                }
                helper.refusal.set(Some(error));
            }
        }
    });
}

pub fn cancel_build(studio: Studio) {
    let helper = studio.helper;
    let Some(id) = helper.build.with_untracked(|b| b.as_ref().map(|b| b.id.clone())) else { return };
    spawn_local(async move {
        let url = helper.url(&format!("/api/builds/{id}"));
        if let Err(error) = glue::helper_request(&url, "DELETE", &helper.token_now(), None).await {
            studio.notify(t!("Could not cancel: {error}", error = error));
        }
        // The log stream brings the final state
    });
}

/// Measures the sandbox of the helper
pub fn load_usage(studio: Studio) {
    let helper = studio.helper;
    helper.sandbox_busy.set(Some("measure".into()));
    spawn_local(async move {
        match glue::helper_request(&helper.url("/api/sandbox"), "GET", &helper.token_now(), None).await {
            Ok(reply) if reply.status == 200 => match serde_json::from_str::<SandboxUsage>(&reply.body) {
                Ok(usage) => {
                    helper.usage.set(Some(usage));
                    helper.sandbox_note.set(None);
                }
                Err(error) => helper.sandbox_note.set(Some((false, error.to_string()))),
            },
            Ok(reply) => helper.sandbox_note.set(Some((false, api_error(reply.status, &reply.body).message))),
            Err(error) => helper.sandbox_note.set(Some((false, error))),
        }
        helper.sandbox_busy.set(None);
    });
}

/// Empties a part of the sandbox (`toolchains`, `builds`, `sources`), then shows what is left
pub fn clean_part(studio: Studio, part: String) {
    let helper = studio.helper;
    let before = helper.usage.with_untracked(|u| u.as_ref().map(|u| u.total));
    helper.sandbox_busy.set(Some(part.clone()));
    spawn_local(async move {
        let url = helper.url(&format!("/api/sandbox/{part}"));
        match glue::helper_request(&url, "DELETE", &helper.token_now(), None).await {
            Ok(reply) if reply.status == 200 => match serde_json::from_str::<SandboxUsage>(&reply.body) {
                Ok(usage) => {
                    let freed = before.map(|b| b.saturating_sub(usage.total)).unwrap_or(0);
                    helper.sandbox_note.set(Some((true, t!("Emptied: {size} freed.", size = human_size(freed)))));
                    helper.usage.set(Some(usage));
                    // The toolchain and the targets it reports may be gone
                    if part == "toolchains" {
                        connect(studio, true).await;
                    }
                }
                Err(error) => helper.sandbox_note.set(Some((false, error.to_string()))),
            },
            Ok(reply) => helper.sandbox_note.set(Some((false, api_error(reply.status, &reply.body).message))),
            Err(error) => helper.sandbox_note.set(Some((false, error))),
        }
        helper.sandbox_busy.set(None);
    });
}

/// Flashes an RP2040 board over USB with the helper's picotool: `firmware` is the ELF (`None`: only
/// reboots it into BOOTSEL mode)
pub fn run_picotool(studio: Studio, board: String, firmware: Option<Arc<Vec<u8>>>) {
    let helper = studio.helper;
    let operation = if firmware.is_some() { "load" } else { "reboot" };
    helper.picotool_busy.set(Some(operation));
    helper.picotool_run.set(None);
    spawn_local(async move {
        let url = helper.url(&format!("/api/picotool/{operation}?board={board}"));
        let token = helper.token_now();
        let reply = match &firmware {
            Some(bytes) => glue::helper_upload(&url, &token, bytes).await,
            None => glue::helper_request(&url, "POST", &token, None).await,
        };
        let run = match reply {
            Ok(reply) if reply.status == 200 => serde_json::from_str::<PicotoolRun>(&reply.body)
                .unwrap_or_else(|e| PicotoolRun { ok: false, message: e.to_string(), log: Vec::new() }),
            Ok(reply) => PicotoolRun { ok: false, message: api_error(reply.status, &reply.body).message, log: Vec::new() },
            Err(error) => PicotoolRun {
                ok: false,
                message: unreachable_message(&helper.address.get_untracked(), &error),
                log: Vec::new(),
            },
        };
        if run.ok {
            studio.notify(run.message.clone());
            if operation == "load" {
                studio.record_flash();
            }
        }
        helper.picotool_run.set(Some(run));
        helper.picotool_busy.set(None);
    });
}

/// Flashes a board through a debug probe with the helper's probe-rs (the chip of the board's probe
/// method): writes, verifies and starts the firmware ELF
pub fn run_probe_rs(studio: Studio, board: String, firmware: Arc<Vec<u8>>) {
    let helper = studio.helper;
    helper.probe_busy.set(true);
    helper.probe_run.set(None);
    helper.probe_progress.set(None);
    // Its progress, while it runs (the step, the share of it done)
    spawn_local(async move {
        let url = helper.url("/api/probe-rs/progress");
        while helper.probe_busy.get_untracked() {
            if let Ok(reply) = glue::helper_request(&url, "GET", &helper.token_now(), None).await
                && reply.status == 200
                && let Ok(progress) = serde_json::from_str::<ProbeProgress>(&reply.body)
                && helper.probe_busy.get_untracked()
                && progress.step.is_some()
            {
                helper.probe_progress.set(Some(progress));
            }
            gloo_sleep(250).await;
        }
    });
    spawn_local(async move {
        let url = helper.url(&format!("/api/probe-rs/download?board={board}"));
        let token = helper.token_now();
        let run = match glue::helper_upload(&url, &token, &firmware).await {
            Ok(reply) if reply.status == 200 => serde_json::from_str::<PicotoolRun>(&reply.body)
                .unwrap_or_else(|e| PicotoolRun { ok: false, message: e.to_string(), log: Vec::new() }),
            Ok(reply) => PicotoolRun { ok: false, message: api_error(reply.status, &reply.body).message, log: Vec::new() },
            Err(error) => PicotoolRun {
                ok: false,
                message: unreachable_message(&helper.address.get_untracked(), &error),
                log: Vec::new(),
            },
        };
        if run.ok {
            studio.notify(run.message.clone());
            studio.record_flash();
        }
        helper.probe_run.set(Some(run));
        helper.probe_busy.set(false);
        helper.probe_progress.set(None);
    });
}

/// Text with `code` spans
fn rich(text: &str) -> impl IntoView + use<> {
    text.split('`')
        .enumerate()
        .map(|(i, part)| {
            if i % 2 == 1 {
                view! { <code class="select">{part.to_string()}</code> }.into_any()
            } else {
                part.to_string().into_any()
            }
        })
        .collect_view()
}

/// The system C compiler is missing: why a build needs it, and how to install it
fn c_compiler_notice(c: &CCompiler) -> impl IntoView + use<> {
    let steps = c.instructions.iter().map(|step| view! { <li>{rich(step)}</li> }).collect_view();
    view! {
        <div class="c-compiler-missing" id="c-compiler-missing" role="alert">
            <p><strong>{t!("A C compiler is needed to build, and none is installed on this computer.")}</strong></p>
            <p class="small">{rich(&c.reason)}</p>
            <p class="small"><strong>{t!("How to install it:")}</strong></p>
            <ol class="small">{steps}</ol>
        </div>
    }
}

/// The disk space of the sandbox, part by part, each with a button that empties it (a second click
/// confirms)
#[component]
fn SandboxPanel() -> impl IntoView {
    let studio = use_studio();
    let helper = studio.helper;
    let confirm = RwSignal::new(None::<String>);
    let busy = move || helper.sandbox_busy.get().is_some() || helper.is_building();
    // Why the sandbox cannot be measured or emptied now, if it cannot
    let busy_reason = move || match () {
        _ if helper.is_building() => Some(t!("Cleaning waits until the build ends.")),
        _ if helper.sandbox_busy.get().is_some() => Some(t!("Wait: the sandbox is being measured or emptied.")),
        _ => None,
    };
    let parts = move || {
        let usage = helper.usage.get()?;
        let total = usage.total.max(1);
        let rows = usage
            .parts
            .iter()
            .map(|part| {
                let id = part.id.clone();
                let share = part.bytes as f64 * 100.0 / total as f64;
                let (id_click, id_confirm, id_label) = (id.clone(), id.clone(), id.clone());
                let asking = move || confirm.get().as_deref() == Some(id_confirm.as_str());
                let asking_label = asking.clone();
                let empty = part.bytes == 0;
                view! {
                    <li class="sandbox-part" id=format!("sandbox-{id}")>
                        <div class="sandbox-part-head">
                            <strong>{part.label.clone()}</strong>
                            <span class="sandbox-size">{human_size(part.bytes)} <span class="muted">{format!(" \u{b7} {share:.0} %")}</span></span>
                        </div>
                        <div class="sandbox-bar" aria-hidden="true">
                            <span style=format!("width: {:.1}%", share.clamp(0.0, 100.0))></span>
                        </div>
                        <p class="small muted">{part.description.clone()}</p>
                        <button
                            class="btn btn-small"
                            class:btn-danger=asking
                            id=format!("sandbox-clean-{id}")
                            disabled=move || busy() || empty
                            title=move || if empty { Some(t!("Nothing to empty: it takes no space.")) } else { busy_reason() }
                            on:click=move |_| {
                                if confirm.get_untracked().as_deref() == Some(id_click.as_str()) {
                                    confirm.set(None);
                                    clean_part(studio, id_click.clone());
                                } else {
                                    confirm.set(Some(id_click.clone()));
                                }
                            }
                        >
                            {move || {
                                if helper.sandbox_busy.get().as_deref() == Some(id_label.as_str()) {
                                    t!("Emptying\u{2026}")
                                } else if asking_label() {
                                    t!("Click again to empty")
                                } else {
                                    t!("Empty")
                                }
                            }}
                        </button>
                    </li>
                }
            })
            .collect_view();
        Some(view! {
            <p class="small">
                {t!("The sandbox takes")} " " <strong id="sandbox-total">{human_size(usage.total)}</strong> " " {t!("in")} " "
                <code class="break">{usage.dir.clone()}</code>
            </p>
            <ul class="sandbox-parts">{rows}</ul>
        })
    };
    view! {
        <details class="sandbox-panel" id="sandbox-panel" on:toggle=move |_| {
            if helper.usage.get_untracked().is_none() && helper.sandbox_busy.get_untracked().is_none() {
                load_usage(studio);
            }
        }>
            <summary>
                {t!("Disk space of the sandbox")}
                {move || helper.usage.get().map(|u| format!(": {}", human_size(u.total)))}
            </summary>
            {parts}
            <div class="row-actions">
                <button class="btn btn-small" id="sandbox-measure" disabled=busy title=busy_reason on:click=move |_| {
                    confirm.set(None);
                    load_usage(studio);
                }>
                    {move || if helper.sandbox_busy.get().as_deref() == Some("measure") { t!("Measuring\u{2026}") } else { t!("Measure again") }}
                </button>
            </div>
            {move || helper.is_building().then(|| view! { <p class="small muted">{t!("Cleaning waits until the build ends.")}</p> })}
            {move || helper.sandbox_note.get().map(|(ok, text)| view! {
                <p class=if ok { "small ok helper-message" } else { "small field-error helper-message" }>{text}</p>
            })}
        </details>
    }
}

/// Follows the log of a build from the lines already received, until it ends
fn follow(studio: Studio, id: &str) {
    let helper = studio.helper;
    helper.stop_stream();
    let generation = helper.generation.get_value();
    let from = helper.seen.get_value();
    let url = helper.url(&format!("/api/builds/{id}/log?from={from}"));
    let id = id.to_string();
    let current = move || helper.generation.get_value() == generation;
    let stop = glue::helper_stream(
        &url,
        &helper.token_now(),
        move |events| {
            if !current() {
                return;
            }
            let mut lines = Vec::new();
            let mut status = None;
            for (event, data) in events {
                match event.as_str() {
                    "line" => lines.push(data),
                    "status" => status = serde_json::from_str::<BuildStatus>(&data).ok().or(status),
                    _ => {}
                }
            }
            if !lines.is_empty() {
                helper.seen.update_value(|n| *n += lines.len());
                helper.log.update(|log| {
                    let room = MAX_LINES.saturating_sub(log.len());
                    if lines.len() > room && room > 0 {
                        lines.truncate(room - 1);
                        lines.push(t!("\u{2026} (the rest of the log is not shown)"));
                    } else {
                        lines.truncate(room);
                    }
                    log.extend(lines);
                });
            }
            if let Some(status) = status {
                helper.build.set(Some(status));
            }
        },
        move |error| {
            if !current() {
                return;
            }
            let state = helper.build.with_untracked(|b| b.as_ref().filter(|b| b.id == id).map(|b| b.state));
            match state {
                Some(BuildState::Succeeded) => spawn_local(fetch_elf(studio)),
                Some(BuildState::Running) => {
                    // The stream broke (the helper stopped?): check, and resume if it still runs
                    let reason = error.unwrap_or_else(|| t!("the stream ended"));
                    helper.log.update(|l| l.push(t!("(lost the helper: {reason})", reason = reason)));
                    spawn_local(async move {
                        gloo_sleep(1500).await;
                        connect(studio, true).await;
                    });
                }
                _ => {}
            }
        },
    );
    helper.stop.set_value(Some(stop));
}

async fn gloo_sleep(ms: i32) {
    let promise = js_sys::Promise::new(&mut |resolve, _| {
        if let Some(window) = web_sys::window() {
            let _ = window.set_timeout_with_callback_and_timeout_and_arguments_0(&resolve, ms);
        }
    });
    let _ = wasm_bindgen_futures::JsFuture::from(promise).await;
}

/// Brings the ELF of a successful build to the Flash step
async fn fetch_elf(studio: Studio) {
    let helper = studio.helper;
    let Some(status) = helper.build.get_untracked() else { return };
    let Some(name) = status.elf_name.clone() else { return };
    let url = helper.url(&format!("/api/builds/{}/elf", status.id));
    match glue::helper_bytes(&url, &helper.token_now()).await {
        Ok(bytes) => {
            // Its real size prevails over the estimate while the configuration is the one built
            let firmware = studio_core::image::Firmware::from_elf(&bytes).ok();
            studio.record_build(status.fingerprint.clone(), &name, firmware.as_ref());
            studio.firmware.set(Some(LoadedFile { name, bytes: Arc::new(bytes), fingerprint: Some(status.fingerprint.clone()) }));
            studio.notify(t!("Firmware built: it is ready on the Flash step"));
        }
        Err(error) => helper.log.update(|l| l.push(t!("Could not fetch the firmware: {error}", error = error))),
    }
}

/// The "Local helper" card of the Build section: how to start it, the connection, what it
/// offers, and the build button
#[component]
pub fn HelperCard() -> impl IntoView {
    let studio = use_studio();
    let helper = studio.helper;
    let target = move || studio.with_resolved(|r| r.board.target.clone()).unwrap_or_default();
    let blocking = move || {
        let catalog = studio.catalog.get()?;
        studio.spec.with(|spec| spec.as_ref().map(|s| validate::has_errors(&validate::validate(&catalog, s))))
    };
    // Why the build button is disabled
    let blocker = move || -> Option<String> {
        let health = helper.health()?;
        if blocking().unwrap_or(true) {
            return Some(t!("Fix the blocking problems listed in Checks first."));
        }
        if health.lacks_c_compiler() {
            return Some(t!("Install the C compiler first (see why and how above)."));
        }
        // A helper with a sandbox installs the toolchain and the target as the build starts
        if health.rustc.is_none() && !health.installs_tools() {
            return Some(t!("The helper found no Rust toolchain: install it from rustup.rs."));
        }
        let target = target();
        if !health.has_target(&target) && !health.installs_tools() {
            return Some(t!("Install the Rust target of this board first: {command}", command = target_install_command(&target)));
        }
        if helper.is_building() {
            return Some(t!("A build is running."));
        }
        None
    };
    let badge = move || match helper.link.get() {
        Link::Connected(_) => view! { <span class="badge badge-ok">{t!("connected")}</span> }.into_any(),
        Link::Connecting => view! { <span class="badge">{t!("connecting\u{2026}")}</span> }.into_any(),
        _ => view! { <span class="badge">{t!("not connected")}</span> }.into_any(),
    };
    let connect_now = move || spawn_local(connect(studio, false));

    let setup = move || {
        let message = match helper.link.get() {
            Link::NeedsToken(m) => Some(("field-error", m)),
            Link::Refused(m) | Link::Unreachable(m) => Some(("field-error", m)),
            Link::Connecting => Some(("muted", t!("Connecting\u{2026}"))),
            _ => None,
        };
        view! {
            <ol class="steps small">
                // The hosted app: the helper builds a printhor checkout, so a first visit needs one
                {(!glue::page_is_local()).then(|| view! {
                    <li>
                        {t!("Once: install Rust (rustup.rs) and get the printhor sources (keep them up to date with git pull):")} " "
                        <code class="select">{CLONE_COMMAND}</code>
                    </li>
                })}
                <li>
                    {t!("In a terminal, in the printhor-studio directory of your printhor checkout, run")} " "
                    <code class="select">{start_command()}</code>
                </li>
                <li>{t!("Paste the token it prints and connect. The app remembers it.")}</li>
                {(!glue::page_is_local()).then(|| view! {
                    <li>{t!("Your browser may ask to let this page access devices on your local network: allow it. The helper runs on this computer only, and nothing else is reached.")}</li>
                })}
            </ol>
            <form
                class="inline-form helper-form"
                on:submit=move |ev| {
                    ev.prevent_default();
                    connect_now();
                }
            >
                <input
                    type="text"
                    id="helper-address"
                    class="helper-address"
                    aria-label=t!("Helper address")
                    spellcheck="false"
                    autocomplete="off"
                    prop:value=move || helper.address.get()
                    on:input=move |ev| helper.address.set(event_target_value(&ev))
                />
                <input
                    type="text"
                    id="helper-token"
                    aria-label=t!("Helper token")
                    placeholder=t!("Token")
                    spellcheck="false"
                    autocomplete="off"
                    prop:value=move || helper.token.get()
                    on:input=move |ev| helper.token.set(event_target_value(&ev))
                />
                <button class="btn btn-primary" type="submit" id="helper-connect">
                    {t!("Connect")}
                </button>
            </form>
            {message.map(|(class, text)| view! { <p class=format!("small helper-message {class}")>{text}</p> })}
        }
        .into_any()
    };

    let connected = move |health: Arc<Health>| {
        let rev = health.source.git_rev.as_deref().map(|r| format!(" @ {}", &r[..r.len().min(8)])).unwrap_or_default();
        let source = format!(
            "{} \u{b7} printhor {}{rev}{}",
            health.checkout,
            health.source.version,
            if health.source.dirty { t!(" (modified)") } else { String::new() }
        );
        let health_target = health.clone();
        let target_line = move || {
            let target = target();
            if health_target.has_target(&target) {
                view! { <span>{target} " " <span class="ok">{t!("\u{2713} installed")}</span></span> }.into_any()
            } else if health_target.installs_tools() {
                view! { <span>{target} " " <span class="muted">{t!("installed by the helper on the first build")}</span></span> }
                    .into_any()
            } else {
                view! {
                    <span>
                        {target.clone()} " " <span class="field-error">{t!("missing: ")}</span>
                        <code class="select">{target_install_command(&target)}</code>
                    </span>
                }
                .into_any()
            }
        };
        view! {
            <dl class="facts">
                <dt>{t!("Checkout")}</dt>
                <dd class="break">{source}</dd>
                <dt>{t!("Tools")}</dt>
                <dd class="break">
                    {match &health.sandbox {
                        Some(sandbox) => t!("sandbox {dir}", dir = sandbox.dir),
                        None => t!("the system's (PATH)"),
                    }}
                </dd>
                <dt>{t!("Toolchain")}</dt>
                <dd>
                    {match (&health.rustc, health.installs_tools()) {
                        (Some(rustc), _) => rustc.clone(),
                        (None, true) => t!("installed by the helper on the first build"),
                        (None, false) => t!("none found"),
                    }}
                </dd>
                <dt>{t!("Target")}</dt>
                <dd>{target_line}</dd>
                {health.c_compiler.clone().map(|c| view! {
                    <dt>{t!("C compiler")}</dt>
                    <dd class="break">
                        {if c.found {
                            view! { <span>{c.name.clone().unwrap_or_default()} " " <span class="ok">"\u{2713}"</span></span> }.into_any()
                        } else {
                            view! { <span class="field-error">{t!("missing (needed to build: see below)")}</span> }.into_any()
                        }}
                    </dd>
                })}
                {health.sandbox.as_ref().and_then(|s| s.activity.clone()).map(|a| view! {
                    <dt>{t!("Installing")}</dt>
                    <dd>{a}</dd>
                })}
                {health.sandbox.as_ref().and_then(|s| s.error.clone()).map(|e| view! {
                    <dt>{t!("Last install")}</dt>
                    <dd class="field-error break">{e}</dd>
                })}
            </dl>
            {health.c_compiler.as_ref().filter(|c| !c.found).map(c_compiler_notice)}
            {move || helper.catalog_note.get().map(|(ok, text)| view! {
                <p class=if ok { "small muted helper-message" } else { "small note helper-message" }>{text}</p>
            })}
            <div class="row-actions helper-actions">
                <button
                    class="btn btn-primary"
                    id="helper-build"
                    disabled=move || blocker().is_some()
                    title=blocker
                    on:click=move |_| start_build(studio)
                >
                    {move || if helper.is_building() { t!("Building\u{2026}") } else { t!("Build firmware") }}
                </button>
                <button class="btn" id="helper-disconnect" on:click=move |_| disconnect(studio)>
                    {t!("Disconnect")}
                </button>
            </div>
            {move || blocker().map(|b| view! { <p class="small muted helper-message">{b}</p> })}
            {health.installs_tools().then(|| view! { <SandboxPanel /> })}
            {move || helper.refusal.get().filter(|e| e.code != "busy").map(|e| view! {
                <div class="helper-message">
                    <p class="small field-error">{e.message.clone()}</p>
                    <ul class="small field-error">
                        {e.details.iter().map(|d| view! { <li>{rich(d)}</li> }).collect_view()}
                    </ul>
                </div>
            })}
        }
        .into_any()
    };

    view! {
        <div class="backend backend-helper" id="helper-card" class:current=move || helper.is_connected()>
            <div class="backend-head">
                <strong>{t!("Local helper")}</strong>
                {badge}
            </div>
            <p class="muted small">
                {t!("A small program on this computer builds the firmware and sends it back to this app, ready to \
                 flash. It downloads the Rust toolchain and the other tools it needs into a sandbox of its own; \
                 only a C compiler must be installed on the system.")}
            </p>
            {move || match helper.health() {
                Some(health) => connected(health),
                None => setup(),
            }}
        </div>
    }
}

fn line_class(line: &str) -> &'static str {
    let trimmed = line.trim_start();
    if line.starts_with("$ ") {
        "log-cmd"
    } else if trimmed.starts_with("error") || line.starts_with("Failed after") {
        "log-error"
    } else if trimmed.starts_with("warning") {
        "log-warn"
    } else if line.starts_with("Built ") {
        "log-done"
    } else {
        ""
    }
}

fn seconds(ms: f64) -> String {
    let s = (ms / 1000.0).max(0.0);
    if s < 60.0 { format!("{s:.0} s") } else { format!("{}:{:02}", (s / 60.0) as u64, (s % 60.0) as u64) }
}

/// The build shown: its state, the live log, and the firmware once built
#[component]
pub fn BuildRun() -> impl IntoView {
    let studio = use_studio();
    let helper = studio.helper;
    let now = RwSignal::new(js_sys::Date::now());
    if let Ok(handle) = set_interval_with_handle(move || now.set(js_sys::Date::now()), Duration::from_secs(1)) {
        on_cleanup(move || handle.clear());
    }
    let log_ref = NodeRef::<leptos::html::Div>::new();
    Effect::new(move |_| {
        if let Some(element) = log_ref.get() {
            glue::follow_tail(&element);
        }
    });
    let state = move || helper.build.with(|b| b.as_ref().map(|b| b.state));
    let running = move || state() == Some(BuildState::Running);
    let elapsed = move || {
        helper.build.with(|b| {
            b.as_ref()
                .map(|b| {
                    if b.state == BuildState::Running {
                        seconds(now.get() - b.started_ms as f64)
                    } else {
                        seconds(b.elapsed_ms as f64)
                    }
                })
                .unwrap_or_default()
        })
    };
    let badge = move || {
        let (class, label) = match state() {
            Some(s @ BuildState::Running) => ("badge badge-accent pulse", s.label()),
            Some(s @ BuildState::Succeeded) => ("badge badge-ok", s.label()),
            Some(s @ BuildState::Failed) => ("badge badge-error", s.label()),
            Some(s @ BuildState::Cancelled) => ("badge", s.label()),
            None => ("badge", String::new()),
        };
        view! { <span class=class id="build-state">{label}</span> }
    };
    let what = move || helper.build.with(|b| b.as_ref().map(|b| b.profile.clone()).unwrap_or_default());
    let stale = move || {
        let built = helper.build.with(|b| b.as_ref().map(|b| b.fingerprint.clone()));
        let current = studio.spec.with(|s| s.as_ref().map(|s| s.fingerprint()));
        built.is_some() && built != current
    };
    let firmware = move || {
        let status = helper.build.get()?;
        let name = status.elf_name.clone()?;
        let loaded = studio.firmware.with(|f| f.as_ref().is_some_and(|f| f.name == name));
        let size = status.elf_size.map(|s| format!(" ({:.1} MB ELF)", s as f64 / 1_048_576.0)).unwrap_or_default();
        let download_name = name.clone();
        Some(view! {
            <div class="build-result">
                <p class="ok small">
                    {t!("Firmware")} " " <code>{name.clone()}</code> {size}
                    " \u{b7} "
                    {if loaded { t!("loaded for flashing") } else { t!("fetching\u{2026}") }}
                </p>
                <div class="row-actions">
                    <a
                        class="btn btn-primary"
                        id="build-to-flash"
                        href=Route::step(Step::Flash).href()
                        on:click=move |ev| {
                            ev.prevent_default();
                            studio.navigate(Route::step(Step::Flash));
                        }
                    >
                        {t!("Continue to Flash")}
                    </a>
                    <button
                        class="btn"
                        disabled=!loaded
                        title=(!loaded).then(|| t!("Wait: the firmware is being fetched from the helper."))
                        on:click=move |_| {
                            if let Some(file) = studio.firmware.get_untracked() {
                                glue::download(&download_name, &file.bytes, "application/octet-stream");
                            }
                        }
                    >
                        {t!("Download ELF")}
                    </button>
                </div>
            </div>
        })
    };
    let failure = move || {
        helper.build.with(|b| {
            b.as_ref().filter(|b| b.state == BuildState::Failed).and_then(|b| b.error.clone()).map(|error| {
                view! { <div class="build-result"><p class="field-error small">{error}</p></div> }
            })
        })
    };
    view! {
        <Show when=move || helper.build.with(|b| b.is_some())>
            <div class="build-run" id="build-run">
                <div class="build-run-head">
                    {badge}
                    <span class="small">{what}</span>
                    <span class="small muted">{elapsed}</span>
                    <span class="spacer"></span>
                    <Show when=running>
                        <button class="btn btn-small btn-danger" id="build-cancel" on:click=move |_| cancel_build(studio)>
                            {t!("Cancel")}
                        </button>
                    </Show>
                </div>
                <Show when=stale>
                    <p class="small note build-stale">
                        {t!("Built from an earlier configuration: build again to include the latest changes.")}
                    </p>
                </Show>
                <div class="build-log" id="build-log" node_ref=log_ref role="log">
                    <For
                        each=move || 0..helper.log.with(|l| l.len())
                        key=|i| *i
                        children=move |i| {
                            let text = helper.log.with_untracked(|l| l.get(i).cloned().unwrap_or_default());
                            let class = line_class(&text);
                            view! { <div class=class>{text}</div> }
                        }
                    />
                </div>
                {failure}
                {firmware}
            </div>
        </Show>
    }
}
