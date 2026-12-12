//! Importing a Klipper or Marlin configuration (see `studio_core::import`). The header button opens
//! a dialog: the files are read in the browser, the board, purpose and kinematics they tell are
//! proposed (and can be changed), and the dialog shows what the configuration would get before it
//! replaces the one being edited: the pins of the files against the ones of the printhor board
//! (first: what does not match will not work as wired), the parameters, the features, and what is
//! not carried over.

use leptos::portal::Portal;
use leptos::prelude::*;
use leptos::task::spawn_local;
use std::sync::Arc;
use studio_core::import::{self, Applied, Machine, PinStatus, SourceFile};
use studio_core::machine::{Kinematics, Purpose, purpose_support};
use studio_core::validate::{Severity, validate};
use wasm_bindgen::JsCast;

use crate::app::use_studio;
use crate::glue;
use crate::route::{Route, Step};

/// The header button (beside the prebuilt firmwares) and its dialog
#[component]
pub fn ImportButton() -> impl IntoView {
    let open = RwSignal::new(false);
    view! {
        <button
            class="btn btn-small import-open"
            id="import-open"
            title=t!("Import the settings of a machine from its Klipper (printer.cfg) or Marlin (Configuration.h) configuration")
            on:click=move |_| open.set(true)
        >
            // A narrow header shows the short label, to keep the three buttons on one line
            <span class="label-long">{t!("\u{2b06} Import Klipper / Marlin")}</span>
            <span class="label-short">{t!("\u{2b06} Import")}</span>
        </button>
        // In the body, not in the header: its stacking context (and, on a phone, the transform of the
        // pager it is in) would put the dialog under the footer bar
        <Show when=move || open.get()>
            <Portal>
                <ImportDialog open=open />
            </Portal>
        </Show>
    }
}

#[component]
fn ImportDialog(open: RwSignal<bool>) -> impl IntoView {
    let studio = use_studio();
    let machine = RwSignal::new(None::<Arc<Machine>>);
    let error = RwSignal::new(None::<String>);
    let reading = RwSignal::new(false);
    let board = RwSignal::new(String::new());
    let purpose = RwSignal::new(None::<Purpose>);
    let kinematics = RwSignal::new(None::<Kinematics>);

    let close = move || open.set(false);

    // The files: read, parsed, and the choices they tell proposed
    let on_files = move |ev: leptos::ev::Event| {
        let Some(input) = ev.target().and_then(|t| t.dyn_into::<web_sys::HtmlInputElement>().ok()) else { return };
        reading.set(true);
        error.set(None);
        spawn_local(async move {
            let result = glue::read_files(&input).await;
            reading.set(false);
            let files = match result {
                Ok(files) if files.is_empty() => return,
                Ok(files) => files,
                Err(e) => {
                    error.set(Some(t!("The files could not be read: {error}", error = e)));
                    return;
                }
            };
            let files: Vec<SourceFile> =
                files.into_iter().map(|(name, bytes)| SourceFile { name, text: String::from_utf8_lossy(&bytes).into_owned() }).collect();
            let Some(catalog) = studio.catalog.get_untracked() else { return };
            match import::parse(&catalog, &files) {
                Ok(m) => {
                    // The board of the files, else the one being configured, else the first one
                    let current = studio.spec.with_untracked(|s| s.as_ref().map(|s| s.board.clone()));
                    let pick = m
                        .board
                        .clone()
                        .or(current)
                        .filter(|b| catalog.board(b).is_some())
                        .or_else(|| catalog.boards.first().map(|b| b.id.clone()))
                        .unwrap_or_default();
                    board.set(pick.clone());
                    let supported = |p: Purpose| catalog.board(&pick).is_some_and(|b| purpose_support(&catalog, b, p).is_supported());
                    purpose.set(Some(m.purpose).filter(|p| supported(*p)).or_else(|| Purpose::ALL.into_iter().find(|p| supported(*p))));
                    kinematics.set(Some(m.kinematics));
                    machine.set(Some(Arc::new(m)));
                }
                Err(e) => {
                    machine.set(None);
                    error.set(Some(e.to_string()));
                }
            }
            input.set_value("");
        });
    };

    // The configuration the import gives with the choices
    let applied = Memo::new(move |_| -> Option<Result<Applied, String>> {
        let m = machine.get()?;
        let catalog = studio.catalog.get()?;
        let (board, purpose, kinematics) = (board.get(), purpose.get()?, kinematics.get()?);
        Some(import::apply(&catalog, &m, &board, purpose, kinematics).map_err(|e| e.to_string()))
    });

    let do_import = move |_| {
        let Some(Ok(result)) = applied.get_untracked() else { return };
        let mismatches = result.pins.iter().filter(|p| p.status == PinStatus::Mismatch).count();
        let n = result.settings.len();
        studio.spec.set(Some(result.spec));
        // The board runs the other firmware: neither built nor flashed
        studio.forget_synced();
        open.set(false);
        studio.navigate(Route::section(Step::Review, "checks"));
        let source = machine.get_untracked().map(|m| m.source.label()).unwrap_or_default();
        if mismatches > 0 {
            studio.notify(t!(
                "Imported from {source}: {n} parameter(s). {pins} pin(s) do not match the board: check them before powering the machine.",
                source = source,
                n = n,
                pins = mismatches
            ));
        } else {
            studio.notify(t!("Imported from {source}: {n} parameter(s).", source = source, n = n));
        }
    };

    // The choices
    let board_options = move || {
        let catalog = studio.catalog.get()?;
        Some(
            catalog
                .boards
                .iter()
                .map(|b| {
                    let id = b.id.clone();
                    let selected = move || board.get() == id;
                    view! { <option value=b.id.clone() selected=selected>{b.label.clone()}</option> }
                })
                .collect_view(),
        )
    };
    let purpose_options = move || {
        let catalog = studio.catalog.get()?;
        let b = catalog.board(&board.get())?.clone();
        Some(
            Purpose::ALL
                .into_iter()
                .filter(|p| purpose_support(&catalog, &b, *p).is_supported())
                .map(|p| {
                    let selected = move || purpose.get() == Some(p);
                    view! { <option value=p.id() selected=selected>{p.label()}</option> }
                })
                .collect_view(),
        )
    };
    let kinematics_options = move || {
        let p = purpose.get()?;
        Some(
            p.kinematics()
                .iter()
                .copied()
                .map(|k| {
                    let selected = move || kinematics.get() == Some(k);
                    view! { <option value=k.id() selected=selected>{k.label()}</option> }
                })
                .collect_view(),
        )
    };
    let select_board = move |ev: leptos::ev::Event| {
        let id = event_target_value(&ev);
        if let Some(catalog) = studio.catalog.get_untracked()
            && let Some(b) = catalog.board(&id)
        {
            let supported = |p: Purpose| purpose_support(&catalog, b, p).is_supported();
            if !purpose.get_untracked().is_some_and(supported) {
                purpose.set(Purpose::ALL.into_iter().find(|p| supported(*p)));
            }
        }
        board.set(id);
    };
    let select_purpose = move |ev: leptos::ev::Event| {
        let p = Purpose::from_id(&event_target_value(&ev));
        if let Some(p) = p
            && !kinematics.get_untracked().is_some_and(|k| p.kinematics().contains(&k))
        {
            kinematics.set(p.kinematics().first().copied());
        }
        purpose.set(p);
    };
    let select_kinematics = move |ev: leptos::ev::Event| {
        let id = event_target_value(&ev);
        kinematics.set(Kinematics::ALL.into_iter().find(|k| k.id() == id));
    };

    let summary = move || {
        let m = machine.get()?;
        let detected = m.board.as_ref().and_then(|b| studio.catalog.with(|c| c.as_ref().and_then(|c| c.board(b).map(|b| b.label.clone()))));
        Some(view! {
            <dl class="facts import-facts">
                <dt>{t!("Format")}</dt>
                <dd>{m.source.label()}</dd>
                <dt>{t!("Files")}</dt>
                <dd>{m.files.join(", ")}</dd>
                <dt>{t!("Board")}</dt>
                <dd>
                    {match (detected, m.board_hint.clone()) {
                        (Some(label), Some(hint)) => format!("{label} \u{b7} \u{201c}{hint}\u{201d}"),
                        (Some(label), None) => label,
                        (None, Some(hint)) => t!("\u{201c}{hint}\u{201d}: not a board of this studio, pick it below", hint = hint),
                        (None, None) => t!("not named in the files: pick it below"),
                    }}
                </dd>
            </dl>
            <div class="prebuilt-form import-form">
                <label>
                    <span>{t!("Board")}</span>
                    <select id="import-board" on:change=select_board>{board_options}</select>
                </label>
                <label>
                    <span>{t!("Purpose")}</span>
                    <select id="import-purpose" on:change=select_purpose>{purpose_options}</select>
                </label>
                <label>
                    <span>{t!("Kinematics")}</span>
                    <select id="import-kinematics" on:change=select_kinematics>{kinematics_options}</select>
                </label>
            </div>
        })
    };

    let report = move || {
        let result = applied.get()?;
        let a = match result {
            Ok(a) => a,
            Err(e) => return Some(view! { <p class="field-error small">{e}</p> }.into_any()),
        };
        let mismatches = a.pins.iter().filter(|p| p.status == PinStatus::Mismatch).count();
        let warnings = a.pins.iter().filter(|p| p.status == PinStatus::Warning).count();
        let any_mismatch = mismatches > 0;
        let pin_summary = if mismatches + warnings == 0 {
            view! { <p class="ok small">{t!("Every pin of the files matches the board in printhor.")}</p> }.into_any()
        } else {
            view! {
                <p class="small import-alert" class:field-error=any_mismatch>
                    {t!(
                        "{bad} pin(s) do not match the board, {warn} with another mode: the machine will not work as wired until they are fixed.",
                        bad = mismatches,
                        warn = warnings
                    )}
                </p>
            }
            .into_any()
        };
        let mut pins = a.pins.clone();
        pins.sort_by_key(|p| std::cmp::Reverse(p.status));
        let pin_rows = pins
            .into_iter()
            .map(|p| {
                let (class, mark) = match p.status {
                    PinStatus::Matches => ("pin-ok", "\u{2713}"),
                    PinStatus::Info => ("pin-info", "i"),
                    PinStatus::Warning => ("pin-warn", "!"),
                    PinStatus::Mismatch => ("pin-bad", "\u{2715}"),
                };
                view! {
                    <tr class=class>
                        <td class="pin-mark" aria-hidden="true">{mark}</td>
                        <td>
                            <strong>{p.what.clone()}</strong>
                            <div class="muted small">{p.from.clone()}</div>
                        </td>
                        <td><code>{p.theirs.clone()}</code></td>
                        <td><code>{if p.ours.is_empty() { "\u{2014}".to_string() } else { p.ours.clone() }}</code></td>
                        <td class="small">{p.message.clone()}</td>
                    </tr>
                }
            })
            .collect_view();
        let setting_rows = a
            .settings
            .iter()
            .map(|s| {
                let label = match &s.axis {
                    Some(axis) => format!("{} ({axis})", s.label),
                    None => s.label.clone(),
                };
                let unit = s.unit.clone().map(|u| format!(" {u}")).unwrap_or_default();
                view! {
                    <tr>
                        <td title=s.param.clone()>{label}</td>
                        <td><strong>{format!("{}{unit}", s.value)}</strong></td>
                        <td class="muted">{s.was.clone().unwrap_or_else(|| "\u{2014}".to_string())}</td>
                        <td class="muted small"><code>{s.from.clone()}</code></td>
                    </tr>
                }
            })
            .collect_view();
        let feature_rows = a
            .features
            .iter()
            .map(|f| {
                let state = if f.on { t!("on") } else { t!("off") };
                let outcome = match (&f.reason, f.applied) {
                    (_, true) => String::new(),
                    (Some(r), false) => t!("not changed: {reason}", reason = r.clone()),
                    (None, false) => t!("not changed"),
                };
                view! {
                    <li class:muted=!f.applied>
                        <code>{f.feature.clone()}</code> " \u{2192} " <strong>{state}</strong>
                        <span class="muted small">{format!(" \u{b7} {}", f.from)}</span>
                        {(!outcome.is_empty()).then(|| view! { <span class="small field-error">{format!(" \u{b7} {outcome}")}</span> })}
                    </li>
                }
            })
            .collect_view();
        let not_imported = a
            .skipped
            .iter()
            .map(|s| {
                let axis = s.axis.as_ref().map(|a| format!(" ({})", a.to_uppercase())).unwrap_or_default();
                view! { <li><code>{format!("{}{axis} = {}", s.param, s.value)}</code> " \u{b7} " {s.reason.clone()} <span class="muted">{format!(" ({})", s.from)}</span></li> }
            })
            .collect_view();
        let notes = a.notes.iter().map(|n| view! { <li>{n.clone()}</li> }).collect_view();
        let runtime = a.runtime.join("\n");
        let has_runtime = !runtime.is_empty();
        let n_settings = a.settings.len();
        let n_features = a.features.len();
        let n_skipped = a.skipped.len() + a.notes.len();
        // The checks of the configuration it gives (the step rate of the micro-steps imported...)
        let issues: Vec<_> = studio
            .catalog
            .with(|c| c.as_ref().map(|c| validate(c, &a.spec)))
            .unwrap_or_default()
            .into_iter()
            .filter(|i| i.severity != Severity::Info)
            .collect();
        let checks = (!issues.is_empty()).then(|| {
            let rows = issues
                .into_iter()
                .map(|i| {
                    let class = if i.severity == Severity::Error { "field-error" } else { "import-warn" };
                    view! { <li class=class>{i.message}</li> }
                })
                .collect_view();
            view! {
                <section class="import-section">
                    <h3>{t!("Checks of the configuration")}</h3>
                    <ul class="import-list small">{rows}</ul>
                </section>
            }
        });
        Some(
            view! {
                <section class="import-section" id="import-pins">
                    <h3>{t!("Pins")}</h3>
                    {pin_summary}
                    <p class="muted small">
                        {t!("The pins are those of the printhor board crate: they are compared, not imported. A pin wired elsewhere needs the wire moved (or the board crate changed); a pull resistor that differs changes what an input reads at rest.")}
                    </p>
                    <div class="table-scroll">
                        <table class="import-table import-pins">
                            <thead>
                                <tr>
                                    <th><span class="visually-hidden">{t!("Status")}</span></th>
                                    <th>{t!("Function")}</th>
                                    <th>{t!("In the files")}</th>
                                    <th>{t!("printhor")}</th>
                                    <th>{t!("Check")}</th>
                                </tr>
                            </thead>
                            <tbody>{pin_rows}</tbody>
                        </table>
                    </div>
                </section>
                {checks}
                <details class="import-section" open=true>
                    <summary>{t!("Parameters ({n})", n = n_settings)}</summary>
                    <div class="table-scroll">
                        <table class="import-table">
                            <thead>
                                <tr>
                                    <th>{t!("Parameter")}</th>
                                    <th>{t!("Imported")}</th>
                                    <th>{t!("Board default")}</th>
                                    <th>{t!("From")}</th>
                                </tr>
                            </thead>
                            <tbody>{setting_rows}</tbody>
                        </table>
                    </div>
                </details>
                {(n_features > 0).then(|| view! {
                    <details class="import-section" open=true>
                        <summary>{t!("Features ({n})", n = n_features)}</summary>
                        <ul class="import-list">{feature_rows}</ul>
                    </details>
                })}
                {(n_skipped > 0).then(|| view! {
                    <details class="import-section">
                        <summary>{t!("Not imported ({n})", n = n_skipped)}</summary>
                        <ul class="import-list small">{not_imported}{notes}</ul>
                    </details>
                })}
                {has_runtime.then(|| {
                    let text = runtime.clone();
                    view! {
                        <section class="import-section">
                            <h3>{t!("At runtime")}</h3>
                            <p class="muted small">
                                {t!("Not build-time parameters: send them on the console (Verify) once the firmware runs.")}
                            </p>
                            <crate::app::CodeBlock title=t!("G-code") text=Signal::derive(move || text.clone()) />
                        </section>
                    }
                })}
            }
            .into_any(),
        )
    };

    let can_import = move || applied.with(|a| matches!(a, Some(Ok(_))));

    view! {
        <div class="modal-backdrop" on:click=move |_| close()>
            <div
                class="modal panel import-modal"
                id="import-dialog"
                role="dialog"
                aria-modal="true"
                aria-labelledby="import-title"
                tabindex="-1"
                on:click=|ev| ev.stop_propagation()
                on:keydown=move |ev| {
                    if ev.key() == "Escape" {
                        close();
                    }
                }
            >
                <header class="panel-head modal-head">
                    <h2 id="import-title">{t!("Import a Klipper or Marlin configuration")}</h2>
                    <button class="btn btn-small" aria-label=t!("Close") on:click=move |_| close()>"\u{2715}"</button>
                </header>
                <div class="panel-body import-body">
                    <p class="muted small">
                        {t!("Klipper: printer.cfg (and the files it includes, to read them too). Marlin: Configuration.h and Configuration_adv.h. Importing replaces the configuration being edited with one for the board picked, with the settings of the files.")}
                    </p>
                    <label class="btn import-pick">
                        <input
                            type="file"
                            id="import-files"
                            multiple=true
                            accept=".cfg,.h,.conf,.txt,text/plain"
                            on:change=on_files
                        />
                        {move || if reading.get() { t!("Reading\u{2026}") } else { t!("Choose the files\u{2026}") }}
                    </label>
                    {move || error.get().map(|e| view! { <p class="field-error small">{e}</p> })}
                    {summary}
                    {report}
                </div>
                <footer class="modal-foot">
                    <div class="row-actions modal-actions">
                        <button
                            class="btn btn-primary"
                            id="import-apply"
                            disabled=move || !can_import()
                            title=move || match applied.get() {
                                Some(Ok(_)) => None,
                                Some(Err(e)) => Some(e),
                                None => Some(t!("Choose the files of the configuration first.")),
                            }
                            on:click=do_import
                        >
                            {t!("Import")}
                        </button>
                        <button class="btn" on:click=move |_| close()>{t!("Cancel")}</button>
                    </div>
                </footer>
            </div>
        </div>
    }
}
