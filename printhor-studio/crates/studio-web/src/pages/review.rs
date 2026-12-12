//! Step 6: checks, the generated build (features, environment, command line, and how to install
//! the tools it needs) and the runtime settings script. The firmware is built by the local helper (live log, the ELF
//! goes straight to the Flash step) or by hand with the generated command.

use leptos::prelude::*;
use studio_core::settings::{SettingsScope, settings_gcode};
use studio_core::validate;

use crate::app::{CodeBlock, use_studio};
use crate::footprint_ui::FootprintBreakdown;
use crate::{glue, storage};
use crate::helper::{BuildRun, HelperCard};
use crate::prebuilt::PrebuiltResult;
use crate::pages::flash::SdImagePicker;
use crate::pages::setup::BuildSetupGuide;
use studio_core::spec::Shell;
use crate::pages::{IndexEntry, Issues, NextButton, PageHead, SectionIndex, SyncStatus};
use crate::route::Step;

#[component]
pub fn ReviewPage() -> impl IntoView {
    let studio = use_studio();
    let only_changed = RwSignal::new(false);
    let issues = move || {
        let catalog = studio.catalog.get()?;
        let spec = studio.spec.get()?;
        let mut found = validate::validate(&catalog, &spec);
        found.extend(studio.footprint_issues().into_iter().filter(|i| i.severity != studio_core::validate::Severity::Info));
        Some(found)
    };
    let has_errors = move || issues().is_some_and(|i| validate::has_errors(&i));
    let summary = move || {
        studio.with_resolved(|r| {
            let changes = r.spec.overrides.len();
            t!(
                "{board} \u{b7} {profile} \u{b7} {kinematics} \u{b7} {features} feature(s) requested \u{b7} {changes} parameter override(s) \u{b7} {cargo}",
                board = r.board.label,
                profile = studio_core::i18n::tr(&r.profile.label),
                kinematics = r.kinematics().label(),
                features = r.requested.len(),
                changes = changes,
                cargo = r.spec.cargo_profile.label()
            )
        })
    };
    let text = |f: fn(&studio_core::spec::ResolvedSpec) -> Result<String, String>| {
        Signal::derive(move || {
            studio.with_resolved(|r| f(r).unwrap_or_else(|e| format!("# {e}"))).unwrap_or_default()
        })
    };
    // The binary image by hand too (rust-objcopy after the build), remembered in this browser
    let with_bin = RwSignal::new(glue::local_flag(&storage::key("build-bin"), false));
    let command = Signal::derive(move || {
        let bin = with_bin.get();
        studio
            .with_resolved(|r| match r.command_line() {
                Ok(c) => {
                    let mut text = format!("# {}\n{c}", t!("From the printhor/ directory of the checkout"));
                    if bin {
                        text.push_str("\n\n");
                        text.push_str(&r.bin_commands(Shell::Posix));
                    }
                    text
                }
                Err(e) => format!("# {e}"),
            })
            .unwrap_or_default()
    });
    let features_list = text(|r| Ok(r.requested.join("\n")));
    let settings = Signal::derive(move || {
        let scope = if only_changed.get() { SettingsScope::Changed } else { SettingsScope::All };
        studio.with_resolved(|r| settings_gcode(r, scope)).unwrap_or_default()
    });
    // Every parameter with its value, not only the overrides (see BuildSpec::to_json_with_all_values)
    let spec_json = Signal::derive(move || {
        let catalog = studio.catalog.get();
        studio.spec.with(|s| match (s.as_ref(), catalog.as_ref()) {
            (Some(s), Some(catalog)) => s.to_json_with_all_values(catalog),
            (Some(s), None) => s.to_json(),
            _ => String::new(),
        })
    });
    let file_stem = move || {
        studio.spec.with(|s| {
            s.as_ref()
                .map(|s| if s.name.is_empty() { format!("{}-{}", s.board, s.profile) } else { s.name.replace(' ', "-") })
                .unwrap_or_else(|| "printhor".into())
        })
    };

    let entries = Signal::derive(|| {
        [("checks", t!("Checks")), ("footprint", t!("Flash and RAM")), ("build", t!("Build")), ("settings", t!("Runtime settings")), ("file", t!("Configuration file"))]
            .into_iter()
            .map(|(id, label)| IndexEntry::new(id, label, None))
            .collect()
    });

    view! {
        <PageHead title=Step::Review.label()>
            <NextButton from=Step::Review />
        </PageHead>
        <div class="with-index">
        <SectionIndex step=Step::Review entries=entries />
        <div class="sections">
        <p class="muted intro">{summary}</p>
        <section class="panel" id="section-checks" data-spy>
            <header class="panel-head"><h2>{t!("Checks")}</h2></header>
            <div class="panel-body">
            {move || issues().map(|i| view! { <Issues issues=i show_info=true /> })}
            <Show when=move || !has_errors()>
                <p class="ok small">{t!("No blocking problems.")}</p>
            </Show>
            </div>
        </section>
        <section class="panel" id="section-footprint" data-spy>
            <header class="panel-head"><h2>{t!("Flash and RAM")}</h2></header>
            <div class="panel-body"><FootprintBreakdown /></div>
        </section>
        <section class="panel" id="section-build" data-spy>
            <header class="panel-head"><h2>{t!("Build")}</h2></header>
            <div class="panel-body">
            <SyncStatus step=Step::Review />
            <div class="build-options">
                <label>
                    {t!("Cargo profile ")}
                    <select name="cargo-profile" on:change=move |ev| {
                        let value = event_target_value(&ev);
                        if let Some(p) = studio_core::spec::CargoProfile::ALL.into_iter().find(|p| p.name() == value) {
                            studio.update_spec(|s| s.cargo_profile = p);
                        }
                    }>
                        {studio_core::spec::CargoProfile::ALL
                            .into_iter()
                            .map(|p| {
                                let selected = move || studio.spec.with(|s| s.as_ref().is_some_and(|s| s.cargo_profile == p));
                                view! {
                                    <option value=p.name() selected=selected>
                                        {p.label()}
                                    </option>
                                }
                            })
                            .collect_view()}
                    </select>
                </label>
            </div>
            <PrebuiltResult />
            <HelperCard />
            <BuildRun />
            <div class="backends">
                <div class="backend">
                    <strong>{t!("In the browser")}</strong>
                    <span class="badge">{t!("experimental, later")}</span>
                    <p class="muted small">
                        {t!("A Rust compiler running in this app. Today no browser build of rustc can compile Embassy firmware.")}
                    </p>
                </div>
                <div class="backend" class:current=move || !studio.helper.is_connected()>
                    <strong>{t!("By hand")}</strong>
                    <span class="badge badge-ok">{t!("available")}</span>
                    <p class="muted small">
                        {t!("Run the command below in the printhor/ directory of your checkout, then load the ELF \
                         (target/<triple>/<profile>/printhor) on the Flash step (advanced view).")}
                    </p>
                </div>
            </div>
            <label class="switch-label">
                <input
                    type="checkbox"
                    class="switch"
                    name="build-bin"
                    prop:checked=move || with_bin.get()
                    on:change=move |ev| {
                        let on = event_target_checked(&ev);
                        glue::set_local_flag(&storage::key("build-bin"), on);
                        with_bin.set(on);
                    }
                />
                {t!("Also make the binary image (firmware.bin) by command line, after the build")}
            </label>
            <Show when=move || with_bin.get()>
                <SdImagePicker />
            </Show>
            <BuildSetupGuide bin=with_bin />
            <CodeBlock title=t!("Command line") text=command file_name="build.sh" />
            <CodeBlock title=t!("Features (--features)") text=features_list />
            </div>
        </section>
        <section class="panel" id="section-settings" data-spy>
            <header class="panel-head"><h2>{t!("Runtime settings")}</h2></header>
            <div class="panel-body">
            <p class="muted small">
                {t!("Applies the values to a running printhor over the serial console (or from the SD card), \
                 without building again. Settings without a G-code need a new firmware.")}
            </p>
            <label class="switch-label">
                <input
                    type="checkbox"
                    class="switch"
                    name="review-only-changed"
                    prop:checked=move || only_changed.get()
                    on:change=move |ev| only_changed.set(event_target_checked(&ev))
                />
                {t!("Only the changed settings")}
            </label>
            <CodeBlock title="settings.gcode" text=settings file_name="settings.gcode" />
            </div>
        </section>
        <section class="panel" id="section-file" data-spy>
            <header class="panel-head"><h2>{t!("Configuration file")}</h2></header>
            <div class="panel-body">
            <p class="muted small">
                {t!("Everything above comes from this file: keep it, share it, import it later. It keeps the value of every parameter, \
                 not only the changed ones: it builds the same firmware when the defaults of printhor change.")}
            </p>
            <button class="btn" on:click=move |_| glue::download_text(&format!("{}.printhor.json", file_stem()), &spec_json.get_untracked())>
                {t!("Export configuration")}
            </button>
            </div>
        </section>
        </div>
        </div>
    }
}
