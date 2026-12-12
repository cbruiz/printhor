//! Prebuilt firmwares: the builds the repository publishes (see `studio_core::prebuilt`). The
//! header button opens a dialog to pick one by purpose, version, channel and artifact (frame and
//! board). The final builds are always offered; the beta and development ones only when asked.
//! Loading it works as a build of the helper: its configuration replaces the one being edited (every
//! step shows its settings), and its BIN image is ready on the Flash step (placed at the
//! application base of the board, its static RAM as its build description tells it).

use leptos::portal::Portal;
use leptos::prelude::*;
use leptos::task::spawn_local;
use std::sync::Arc;
use studio_core::machine::Purpose;
use studio_core::prebuilt::{Channel, PrebuiltEntry, PrebuiltFilter, PrebuiltIndex, parse_info, spec_from_info};

use crate::app::{LoadedFile, Studio, use_studio};
use crate::route::{Route, Step};
use crate::{glue, storage};

/// The prebuilt firmware loaded, and what loading it found
#[derive(Clone, Debug, PartialEq)]
pub struct LoadedPrebuilt {
    pub entry: PrebuiltEntry,
    /// Where its files are (ends with `/`)
    pub base: String,
    /// The fingerprint of the configuration it was loaded with: a later change makes it stale
    pub fingerprint: String,
    /// The name of its BIN image, as loaded for flashing
    pub file_name: String,
    /// Its static RAM, as its build description tells it (not the builds published before)
    pub static_ram: Option<u32>,
    /// Where its code ends, as its build description tells it (not the builds published before)
    pub code: Option<u32>,
    /// What could not be carried over exactly
    pub notes: Vec<String>,
}

impl LoadedPrebuilt {
    /// Whether it is the firmware of the configuration being edited, loaded for flashing
    pub fn is_current(&self, studio: Studio) -> bool {
        studio.spec.with(|s| s.as_ref().is_some_and(|s| s.fingerprint() == self.fingerprint))
            && studio.firmware.with(|f| f.as_ref().is_some_and(|f| f.name == self.file_name))
    }
}

/// The index of the published builds, as fetched
#[derive(Clone, Debug, PartialEq)]
enum IndexState {
    Loading,
    Ready(Arc<PrebuiltIndex>),
    Failed(String),
}

/// The header button (beside "Start over") and its dialog
#[component]
pub fn PrebuiltButton() -> impl IntoView {
    let open = RwSignal::new(false);
    view! {
        <button
            class="btn btn-small prebuilt-open"
            id="prebuilt-open"
            title=t!("Pick a firmware already built by the project: its settings fill every step")
            on:click=move |_| open.set(true)
        >
            // A narrow header shows the short label, to keep the three buttons on one line
            <span class="label-long">{t!("\u{2b07} Use a prebuilt firmware")}</span>
            <span class="label-short">{t!("\u{2b07} Prebuilt")}</span>
        </button>
        // In the body, not in the header: its stacking context (and, on a phone, the transform of the
        // pager it is in) would put the dialog under the footer bar
        <Show when=move || open.get()>
            <Portal>
                <PrebuiltDialog open=open />
            </Portal>
        </Show>
    }
}

#[component]
fn PrebuiltDialog(open: RwSignal<bool>) -> impl IntoView {
    let studio = use_studio();
    let base = storage::prebuilt_base_url();
    let state = RwSignal::new(IndexState::Loading);
    // The final builds are always offered; the beta and development ones only when asked
    let beta = RwSignal::new(false);
    let dev = RwSignal::new(false);
    let purpose = RwSignal::new(None::<Purpose>);
    let version = RwSignal::new(String::new());
    let channel = RwSignal::new(None::<Channel>);
    let artifact = RwSignal::new(String::new());
    let busy = RwSignal::new(false);
    let error = RwSignal::new(None::<String>);

    let index = move || match state.get() {
        IndexState::Ready(index) => Some(index),
        _ => None,
    };
    let filter = move || PrebuiltFilter { beta: beta.get(), dev: dev.get(), purpose: purpose.get() };
    let filter_untracked =
        move || PrebuiltFilter { beta: beta.get_untracked(), dev: dev.get_untracked(), purpose: purpose.get_untracked() };
    // The choices follow each other: the purpose (among the channels shown), a version of it, a
    // channel that version has, then a build of all of them. Each keeps its value while valid
    let reconcile = move |index: &PrebuiltIndex| {
        let purposes = index.purposes(&filter_untracked());
        if !purpose.get_untracked().is_some_and(|p| purposes.contains(&p)) {
            // The purpose of the machine being configured first
            let current = studio.spec.with_untracked(|s| s.as_ref().and_then(|s| s.purpose));
            let pick = current.filter(|p| purposes.contains(p)).or(purposes.first().copied());
            purpose.set(pick);
        }
        let filter = filter_untracked();
        let versions = index.versions(&filter);
        if !versions.contains(&version.get_untracked()) {
            version.set(versions.first().cloned().unwrap_or_default());
        }
        let v = version.get_untracked();
        let channels = index.channels(&v, &filter);
        if !channel.get_untracked().is_some_and(|c| channels.contains(&c)) {
            channel.set(channels.first().copied());
        }
        let Some(ch) = channel.get_untracked() else {
            artifact.set(String::new());
            return;
        };
        let builds = index.builds(&v, ch, &filter);
        if !builds.iter().any(|b| b.name == artifact.get_untracked()) {
            // The board being configured first
            let board = studio.spec.with_untracked(|s| s.as_ref().map(|s| s.board.clone())).unwrap_or_default();
            let pick = builds.iter().find(|b| b.board == board).or(builds.first());
            artifact.set(pick.map(|b| b.name.clone()).unwrap_or_default());
        }
    };
    let refresh = move || {
        if let Some(index) = index_of_untracked(state) {
            reconcile(&index);
        }
    };
    let fetch_index = {
        let base = base.clone();
        move || {
            let url = format!("{base}index.json");
            state.set(IndexState::Loading);
            spawn_local(async move {
                match glue::fetch(&url).await.and_then(|json| PrebuiltIndex::from_json(&json).map_err(|e| e.to_string())) {
                    Ok(index) => {
                        reconcile(&index);
                        state.set(IndexState::Ready(Arc::new(index)));
                    }
                    Err(e) => state.set(IndexState::Failed(e)),
                }
            });
        }
    };
    fetch_index();

    let selected = move || {
        let index = index()?;
        let entry = index.find(&artifact.get(), channel.get()?, &version.get())?;
        filter().accepts(entry).then(|| entry.clone())
    };
    let close = move || {
        if !busy.get_untracked() {
            open.set(false);
        }
    };
    let load = {
        let base = base.clone();
        move |_| {
            let Some(entry) = selected() else { return };
            let base = base.clone();
            busy.set(true);
            error.set(None);
            spawn_local(async move {
                match load_prebuilt(studio, &base, entry).await {
                    Ok(()) => {
                        busy.set(false);
                        open.set(false);
                    }
                    Err(e) => {
                        busy.set(false);
                        error.set(Some(e));
                    }
                }
            });
        }
    };

    let select_purpose = move |ev: leptos::ev::Event| {
        let code = event_target_value(&ev);
        purpose.set(Purpose::from_id(&code));
        refresh();
    };
    let select_version = move |ev: leptos::ev::Event| {
        version.set(event_target_value(&ev));
        refresh();
    };
    let select_channel = move |ev: leptos::ev::Event| {
        channel.set(Channel::from_code(&event_target_value(&ev)));
        refresh();
    };
    let toggle = move |flag: RwSignal<bool>| {
        move |ev: leptos::ev::Event| {
            flag.set(event_target_checked(&ev));
            refresh();
        }
    };

    let channel_options = move || {
        view! {
            <div class="prebuilt-channels">
                <label class="switch-label" title=t!("Also offer the beta builds: candidates to the next release")>
                    <input type="checkbox" class="switch" id="prebuilt-beta" prop:checked=move || beta.get() on:change=toggle(beta) />
                    {t!("Beta builds")}
                </label>
                <label class="switch-label" title=t!("Also offer the development builds: the latest changes, not tested on the machines")>
                    <input type="checkbox" class="switch" id="prebuilt-dev" prop:checked=move || dev.get() on:change=toggle(dev) />
                    {t!("Development builds")}
                </label>
            </div>
        }
    };
    let form = move || {
        index()?;
        let purposes = move || {
            let index = index_of(state)?;
            let filter = PrebuiltFilter { purpose: None, ..filter() };
            Some(
                index
                    .purposes(&filter)
                    .into_iter()
                    .map(|p| {
                        let selected = move || purpose.get() == Some(p);
                        view! { <option value=p.id() selected=selected>{p.label()}</option> }
                    })
                    .collect_view(),
            )
        };
        let versions = move || {
            let index = index_of(state)?;
            Some(
                index
                    .versions(&filter())
                    .into_iter()
                    .map(|v| {
                        let value = v.clone();
                        let selected = move || version.get() == value;
                        view! { <option value=v.clone() selected=selected>{v.clone()}</option> }
                    })
                    .collect_view(),
            )
        };
        let channels = move || {
            let index = index_of(state)?;
            Some(
                index
                    .channels(&version.get(), &filter())
                    .into_iter()
                    .map(|c| {
                        let selected = move || channel.get() == Some(c);
                        view! { <option value=c.code() selected=selected>{c.label()}</option> }
                    })
                    .collect_view(),
            )
        };
        let artifacts = move || {
            let index = index_of(state)?;
            let ch = channel.get()?;
            Some(
                index
                    .builds(&version.get(), ch, &filter())
                    .into_iter()
                    .map(|b| {
                        let name = b.name.clone();
                        let selected = move || artifact.get() == name;
                        let label = format!("{} \u{b7} {}", b.frame, board_label(studio, &b.board));
                        view! { <option value=b.name.clone() selected=selected>{label}</option> }
                    })
                    .collect_view(),
            )
        };
        let empty = move || index_of(state).is_some_and(|index| index.versions(&filter()).is_empty());
        Some(view! {
            {channel_options}
            <Show
                when=move || !empty()
                fallback=|| view! { <p class="muted small" id="prebuilt-none">{t!("No build matches these options: show the beta or development builds.")}</p> }
            >
                <div class="prebuilt-form">
                    <label>
                        <span>{t!("Purpose")}</span>
                        <select id="prebuilt-purpose" on:change=select_purpose>{purposes}</select>
                    </label>
                    <label>
                        <span>{t!("Version")}</span>
                        <select id="prebuilt-version" on:change=select_version>{versions}</select>
                    </label>
                    <label>
                        <span>{t!("Status")}</span>
                        <select id="prebuilt-channel" on:change=select_channel>{channels}</select>
                    </label>
                    <label>
                        <span>{t!("Build")}</span>
                        <select id="prebuilt-artifact" on:change=move |ev| artifact.set(event_target_value(&ev))>{artifacts}</select>
                    </label>
                </div>
            </Show>
        })
    };
    let details = move || {
        let entry = selected()?;
        let commit = entry.commit.chars().take(8).collect::<String>();
        let known = studio.catalog.with(|c| c.as_ref().is_some_and(|c| c.board(&entry.board).is_some()));
        Some(view! {
            <dl class="facts prebuilt-facts">
                <dt>{t!("File")}</dt>
                <dd><code>{entry.name.clone()}</code></dd>
                <dt>{t!("Frame")}</dt>
                <dd>{entry.frame.clone()}</dd>
                <dt>{t!("Purpose")}</dt>
                <dd>{entry.purpose.label()}</dd>
                <dt>{t!("Board")}</dt>
                <dd>{board_label(studio, &entry.board)}</dd>
                <dt>{t!("Built")}</dt>
                <dd>{entry.built.replace('T', " ").replace('Z', " UTC")}</dd>
                <dt>{t!("Source")}</dt>
                <dd><code>{entry.branch.clone()}</code> " \u{b7} " <code>{commit}</code></dd>
                <dt>{t!("Size")}</dt>
                <dd>{t!("{bytes} bytes", bytes = entry.size)}</dd>
            </dl>
            {(!known).then(|| view! { <p class="field-error small">{t!("This studio does not know its board: it cannot be loaded.")}</p> })}
        })
    };
    let can_load = move || !busy.get() && selected().is_some_and(|e| studio.catalog.with(|c| c.as_ref().is_some_and(|c| c.board(&e.board).is_some())));
    let retry = fetch_index.clone();

    view! {
        <div class="modal-backdrop" on:click=move |_| close()>
            <div
                class="modal panel"
                id="prebuilt-dialog"
                role="dialog"
                aria-modal="true"
                aria-labelledby="prebuilt-title"
                tabindex="-1"
                on:click=|ev| ev.stop_propagation()
                on:keydown=move |ev| {
                    if ev.key() == "Escape" {
                        close();
                    }
                }
            >
                <header class="panel-head modal-head">
                    <h2 id="prebuilt-title">{t!("Use a prebuilt firmware")}</h2>
                    <button class="btn btn-small" aria-label=t!("Close") on:click=move |_| close()>"\u{2715}"</button>
                </header>
                <div class="panel-body">
                    <p class="muted small">
                        {t!("Firmwares built by the project for known machines. Loading one replaces the configuration being \
                         edited with the one it was built with, and leaves its firmware ready on the Flash step.")}
                    </p>
                    {move || match state.get() {
                        IndexState::Loading => view! { <p class="muted loading">{t!("Looking for builds\u{2026}")}</p> }.into_any(),
                        IndexState::Failed(e) => {
                            let retry = retry.clone();
                            view! {
                                <p class="field-error small">{t!("Could not read the list of builds: {error}", error = e)}</p>
                                <button class="btn btn-small" on:click=move |_| retry()>{t!("Try again")}</button>
                            }
                            .into_any()
                        }
                        IndexState::Ready(index) if index.builds.is_empty() => {
                            view! { <p class="muted">{t!("No firmware has been published yet.")}</p> }.into_any()
                        }
                        IndexState::Ready(_) => view! { {form} {details} }.into_any(),
                    }}
                    {move || error.get().map(|e| view! { <p class="field-error small">{e}</p> })}
                    <div class="row-actions modal-actions">
                        <button
                            class="btn btn-primary"
                            id="prebuilt-load"
                            disabled=move || !can_load()
                            title=move || match () {
                                _ if busy.get() => Some(t!("Wait: the firmware is loading.")),
                                _ if can_load() => None,
                                _ if selected().is_none() => Some(t!("Pick a published build first: no build matches the choices above.")),
                                _ => Some(t!("This version of the studio does not know the board of that build.")),
                            }
                            on:click=load
                        >
                            {move || if busy.get() { t!("Loading\u{2026}") } else { t!("Load this firmware") }}
                        </button>
                        <button class="btn" on:click=move |_| close()>{t!("Cancel")}</button>
                    </div>
                </div>
            </div>
        </div>
    }
}

fn index_of(state: RwSignal<IndexState>) -> Option<Arc<PrebuiltIndex>> {
    match state.get() {
        IndexState::Ready(index) => Some(index),
        _ => None,
    }
}

fn index_of_untracked(state: RwSignal<IndexState>) -> Option<Arc<PrebuiltIndex>> {
    match state.get_untracked() {
        IndexState::Ready(index) => Some(index),
        _ => None,
    }
}

/// The name of a board in the catalog, else its id
fn board_label(studio: Studio, id: &str) -> String {
    studio
        .catalog
        .with_untracked(|c| c.as_ref().and_then(|c| c.board(id).map(|b| b.label.clone())))
        .unwrap_or_else(|| id.to_string())
}

/// Fetches a build (its description and its BIN image), and loads it as a build of the configuration
async fn load_prebuilt(studio: Studio, base: &str, entry: PrebuiltEntry) -> Result<(), String> {
    let catalog = studio.catalog.get_untracked().ok_or_else(|| t!("The catalog is not loaded yet."))?;
    let text = glue::fetch(&entry.url(base, "txt")).await?;
    let info = parse_info(&text).map_err(|e| e.to_string())?;
    let imported = spec_from_info(&catalog, &info).map_err(|e| e.to_string())?;
    let board = catalog.board(&imported.spec.board).ok_or_else(|| t!("The catalog has no board `{id}`.", id = imported.spec.board.clone()))?;
    let bin = glue::fetch_bytes(&entry.url(base, "bin")).await?;
    let firmware = studio_core::image::Firmware::from_bin(&bin, &board.memory, info.static_ram)
        .map_err(|e| t!("The firmware is not valid: {error}", error = e))?
        .with_code_size(&board.memory, info.code);

    let mut notes = Vec::new();
    if catalog.source.version != entry.version {
        notes.push(t!(
            "Built from printhor {built}, the studio describes printhor {catalog}: some settings may not show as they are.",
            built = entry.version,
            catalog = catalog.source.version
        ));
    }
    if imported.features_differ {
        notes.push(t!("The features of the configuration are not exactly those of the build."));
    }
    if !imported.unknown_params.is_empty() {
        notes.push(t!("Parameters this studio does not know (left out): {list}", list = imported.unknown_params.join(", ")));
    }
    if !imported.differing_params.is_empty() {
        notes.push(t!("Parameters with another value in the configuration: {list}", list = imported.differing_params.join(", ")));
    }

    let mut spec = imported.spec;
    spec.name = entry.name.clone();
    let file_name = format!("{}.bin", entry.name);
    // As a build: the configuration, its firmware, nothing of an earlier build
    studio.helper.build.set(None);
    studio.helper.log.set(Vec::new());
    studio.helper.refusal.set(None);
    studio.prebuilt.set(Some(LoadedPrebuilt {
        entry: entry.clone(),
        base: base.to_string(),
        fingerprint: spec.fingerprint(),
        file_name: file_name.clone(),
        static_ram: info.static_ram,
        code: info.code,
        notes,
    }));
    let fingerprint = spec.fingerprint();
    studio.spec.set(Some(spec));
    // Its real size prevails over the estimate while the configuration is this one
    studio.record_build(fingerprint.clone(), &file_name, Some(&firmware));
    studio.firmware.set(Some(LoadedFile { name: file_name, bytes: Arc::new(bin), fingerprint: Some(fingerprint) }));
    studio.navigate(Route::section(Step::Review, "build"));
    studio.notify(t!("Firmware {name} loaded: it is ready on the Flash step", name = entry.name));
    Ok(())
}

/// In the Build section: the prebuilt firmware loaded, as the result of a build
#[component]
pub fn PrebuiltResult() -> impl IntoView {
    let studio = use_studio();
    move || {
        let loaded = studio.prebuilt.get()?;
        if !studio.firmware.with(|f| f.as_ref().is_some_and(|f| f.name == loaded.file_name)) {
            return None;
        }
        let current = loaded.is_current(studio);
        let entry = loaded.entry.clone();
        let bin_url = entry.url(&loaded.base, "bin");
        let file_name = loaded.file_name.clone();
        let txt_url = entry.url(&loaded.base, "txt");
        let notes = loaded.notes.iter().map(|n| view! { <li>{n.clone()}</li> }).collect_view();
        Some(view! {
            <div class="build-run prebuilt-result" id="prebuilt-result">
                <div class="build-run-head">
                    <span class="badge badge-ok">{t!("Prebuilt")}</span>
                    <span class="small">{format!("{} \u{b7} {}", entry.version, entry.channel.label())}</span>
                </div>
                <Show when=move || !current>
                    <p class="small note build-stale">
                        {t!("The configuration changed after loading the prebuilt firmware: build it to include the changes.")}
                    </p>
                </Show>
                {(!loaded.notes.is_empty()).then(|| view! { <ul class="small note prebuilt-notes">{notes}</ul> })}
                <div class="build-result">
                    <p class="ok small">
                        {t!("Firmware")} " " <code>{file_name}</code> " \u{b7} " {t!("loaded for flashing")}
                    </p>
                    <div class="row-actions">
                        <a
                            class="btn btn-primary"
                            href=Route::step(Step::Flash).href()
                            on:click=move |ev| {
                                ev.prevent_default();
                                studio.navigate(Route::step(Step::Flash));
                            }
                        >
                            {t!("Continue to Flash")}
                        </a>
                        <a class="btn" href=bin_url target="_blank" rel="noopener">{t!("BIN image")}</a>
                        <a class="btn" href=txt_url target="_blank" rel="noopener">{t!("Build description")}</a>
                    </div>
                </div>
            </div>
        })
    }
}
