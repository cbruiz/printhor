//! Step 1: pick the board; the saved configurations of the workspace.

use leptos::prelude::*;
use leptos::task::spawn_local;
use studio_core::BuildSpec;
use studio_core::flash::method_label;
use wasm_bindgen::JsCast;

use crate::app::use_studio;
use crate::glue;
use crate::pages::{ChoiceCard, NextButton, PageHead};
use crate::route::Step;

#[component]
pub fn BoardPage() -> impl IntoView {
    let studio = use_studio();
    let select = move |board: String| {
        let mut new = false;
        studio.spec.update(|spec| match spec {
            // Same board: keep everything
            Some(spec) if spec.board == board => {}
            _ => {
                let profile = studio
                    .catalog
                    .get_untracked()
                    .and_then(|c| c.board(&board).and_then(|b| b.profiles.first().map(|p| p.id.clone())))
                    .unwrap_or_default();
                *spec = Some(BuildSpec::new(&board, &profile));
                new = true;
            }
        });
        // A new configuration: neither built nor on the board
        if new {
            studio.forget_synced();
        }
    };
    let boards = move || {
        let catalog = studio.catalog.get()?;
        Some(
            catalog
                .boards
                .iter()
                // A board in draft only in the advanced view (or when it is the one chosen)
                .filter(|board| {
                    studio.advanced.get()
                        || board.status != studio_core::catalog::Maturity::Draft
                        || studio.spec.with(|s| s.as_ref().is_some_and(|s| s.board == board.id))
                })
                .map(|board| {
                    let board_id = board.id.clone();
                    let is_board = {
                        let id = board.id.clone();
                        move || studio.spec.with(|s| s.as_ref().is_some_and(|s| s.board == id))
                    };
                    let memory = board.memory;
                    let flash = board.flash.iter().map(method_label).collect::<Vec<_>>().join(" \u{b7} ");
                    let profiles = board.profiles.iter().map(|p| studio_core::i18n::tr(&p.label)).collect::<Vec<_>>().join(" \u{b7} ");
                    let status_class = format!("badge status-{:?}", board.status).to_lowercase();
                    let (label, status) = (board.label.clone(), board.status.label());
                    let identity = format!("{} \u{b7} {} \u{b7} {}", board.vendor, board.mcu, board.core);
                    view! {
                        <ChoiceCard
                            id=format!("board-{}", board.id)
                            class="card board"
                            selected=Signal::derive(is_board.clone())
                            on_pick=move || select(board_id.clone())
                        >
                            <span class="board-head">
                                <span class="board-name">{label}</span>
                                <span class=status_class>{status}</span>
                            </span>
                            <span class="muted small">{identity}</span>
                            <dl class="facts">
                                <dt>{t!("Flash")}</dt>
                                <dd>{t!("{kb} KB for the firmware", kb = memory.app_capacity() / 1024)}</dd>
                                <dt>"RAM"</dt>
                                <dd>{format!("{} KB", memory.ram_size / 1024)}</dd>
                                <dt>{t!("Flashing")}</dt>
                                <dd>{flash}</dd>
                                <dt>{t!("Profiles")}</dt>
                                <dd>{profiles}</dd>
                            </dl>
                        </ChoiceCard>
                    }
                })
                .collect_view(),
        )
    };

    view! {
        <PageHead title=Step::Board.label()>
            <NextButton from=Step::Board />
        </PageHead>
        <section class="panel" id="section-boards" data-spy>
            <header class="panel-head">
                <h2>{t!("Pick your board")}</h2>
            </header>
            <div class="panel-body">
                <p class="muted intro">
                    {t!("The controller board running printhor. Its machine profile follows from the purpose, chosen next.")}
                </p>
                <div class="grid">{boards}</div>
            </div>
        </section>
        <Workspace />
    }
}

/// Saved configurations: save, load, delete, export and import (`.printhor.json`)
#[component]
fn Workspace() -> impl IntoView {
    let studio = use_studio();
    let name = RwSignal::new(String::new());
    let save = move || {
        let n = name.get_untracked().trim().to_string();
        if n.is_empty() {
            studio.notify(t!("Give the configuration a name first"));
        } else {
            studio.save_as(&n);
            name.set(String::new());
        }
    };
    let import = move |ev: leptos::ev::Event| {
        let Some(input) = ev.target().and_then(|t| t.dyn_into::<web_sys::HtmlInputElement>().ok()) else { return };
        spawn_local(async move {
            match glue::read_file(&input).await {
                Ok(Some((file, bytes))) => match BuildSpec::from_json(&String::from_utf8_lossy(&bytes)) {
                    Ok(mut spec) => {
                        // The file keeps every value: only the changes remain overrides
                        if let Some(catalog) = studio.catalog.get_untracked() {
                            spec.drop_default_overrides(&catalog);
                        }
                        studio.spec.set(Some(spec));
                        studio.notify(t!("Imported {file}", file = file));
                    }
                    Err(error) => studio.notify(t!("{file} is not a configuration: {error}", file = file, error = error)),
                },
                Ok(None) => {}
                Err(error) => studio.notify(t!("Import failed: {error}", error = error)),
            }
            input.set_value("");
        });
    };
    let rows = move || {
        studio
            .saved
            .get()
            .into_iter()
            .map(|(n, spec)| {
                let (load_spec, export_spec) = (spec.clone(), spec.clone());
                let (delete_name, export_name) = (n.clone(), n.clone());
                view! {
                    <li class="saved-row">
                        <span>
                            <strong>{n.clone()}</strong>
                            <span class="muted small">{format!(" \u{b7} {} / {}", spec.board, spec.profile)}</span>
                        </span>
                        <span class="row-actions">
                            <button
                                class="btn btn-small"
                                on:click=move |_| {
                                    studio.spec.set(Some(load_spec.clone()));
                                    studio.notify(t!("Configuration loaded"));
                                }
                            >
                                {t!("Load")}
                            </button>
                            <button
                                class="btn btn-small"
                                on:click=move |_| {
                                    let json = match studio.catalog.get_untracked() {
                                        Some(catalog) => export_spec.to_json_with_all_values(&catalog),
                                        None => export_spec.to_json(),
                                    };
                                    glue::download_text(&format!("{export_name}.printhor.json"), &json)
                                }
                            >
                                {t!("Export")}
                            </button>
                            <button
                                class="btn btn-small btn-danger"
                                on:click=move |_| {
                                    studio.saved.update(|s| {
                                        s.remove(&delete_name);
                                    });
                                    crate::storage::store_saved(&studio.saved.get_untracked());
                                }
                            >
                                {t!("Delete")}
                            </button>
                        </span>
                    </li>
                }
            })
            .collect_view()
    };
    view! {
        <section class="panel" id="section-workspace" data-spy>
            <header class="panel-head">
                <h2>{t!("Workspace")}</h2>
            </header>
            <div class="panel-body">
            <p class="muted small">
                {t!("Configurations are kept in this browser (also offline). Export them to share or back them up.")}
            </p>
            <div class="inline-form">
                <input
                    type="text"
                    name="config-name"
                    placeholder=t!("Name of the current configuration")
                    aria-label=t!("Name of the current configuration")
                    prop:value=move || name.get()
                    on:input=move |ev| name.set(event_target_value(&ev))
                    on:keydown=move |ev| {
                        if ev.key() == "Enter" {
                            save();
                        }
                    }
                />
                <button
                    class="btn"
                    prop:disabled=move || studio.spec.with(|s| s.is_none())
                    title=move || studio.spec.with(|s| s.is_none()).then(|| t!("Pick a board first: there is nothing to save yet."))
                    on:click=move |_| save()
                >
                    {t!("Save")}
                </button>
                <label class="btn">
                    {t!("Import\u{2026}")}
                    <input type="file" name="import-config" accept=".json,application/json" class="hidden" on:change=import />
                </label>
            </div>
            <Show
                when=move || studio.saved.with(|s| !s.is_empty())
                fallback=|| view! { <p class="muted small">{t!("No saved configurations yet.")}</p> }
            >
                <ul class="saved">{rows}</ul>
            </Show>
            </div>
        </section>
    }
}
