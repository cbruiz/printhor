//! The pages of the wizard, one per step, and the pieces they share: the sticky page head, the
//! sticky section index, the "next" button, the check lists.

mod board;
mod features;
mod flash;
mod geometry;
mod kinematics;
mod params;
mod purpose;
mod review;
mod setup;
mod tests;
mod verify;

pub use board::BoardPage;
pub use features::FeaturesPage;
pub use flash::FlashPage;
pub use kinematics::KinematicsPage;
pub use params::ParamsPage;
pub use purpose::PurposePage;
pub use review::ReviewPage;
pub use tests::TestsPage;
pub use verify::VerifyPage;

use leptos::prelude::*;
use studio_core::Catalog;
use studio_core::catalog::FeatureGroup;
use studio_core::validate::{Issue, Severity};

use crate::app::use_studio;
use crate::route::{Route, Step};

/// Where a feature is chosen: the step that owns its group (the purpose and the kinematics steps
/// own theirs), at the feature itself
pub fn feature_route(catalog: &Catalog, name: &str) -> Route {
    let group = catalog.feature(name).map(|f| f.group);
    match group {
        Some(FeatureGroup::Board | FeatureGroup::Machine) => Route::step(Step::Purpose),
        Some(FeatureGroup::Kinematics) => Route::step(Step::Kinematics),
        Some(group) => Route {
            step: Step::Features,
            section: Some(features::group_id(group)),
            item: Some(name.to_string()),
            axis: None,
        },
        None => Route::step(Step::Features),
    }
}

/// Where the configuration a check found is fixed: its parameter, its feature, or the place that
/// decides it
pub fn issue_route(catalog: &Catalog, issue: &Issue) -> Option<Route> {
    if let Some(param) = &issue.param {
        return Some(Route::param(param, None));
    }
    if let Some(feature) = &issue.feature {
        return Some(feature_route(catalog, feature));
    }
    Some(match issue.code.as_str() {
        "precision" | "precision-wins" | "precision-performance" => {
            Route::section(Step::Features, &features::group_id(FeatureGroup::Precision))
        }
        // The size: the features take it (each with its measured cost there)
        "flash-overflow" | "flash-high" | "flash-bank" | "image-size" | "ram-overflow" | "ram-high" => Route::step(Step::Features),
        "timing" => Route::param("STEP_PLANNER_CLOCK_FREQUENCY", None),
        "resolve" => Route::step(Step::Board),
        _ => return None,
    })
}

/// A list of check results (errors, warnings and, optionally, the derived figures). Each one links
/// to where it is fixed
#[component]
pub fn Issues(issues: Vec<Issue>, #[prop(optional)] show_info: bool) -> impl IntoView {
    let studio = use_studio();
    let catalog = studio.catalog.get_untracked();
    let items = issues
        .into_iter()
        .filter(|i| show_info || i.severity != Severity::Info || i.param.is_some())
        .map(|issue| {
            let (class, label) = match issue.severity {
                Severity::Error => ("issue issue-error", t!("Error")),
                Severity::Warning => ("issue issue-warn", t!("Warning")),
                Severity::Info => ("issue issue-info", t!("Note")),
            };
            // An override of a parameter the catalog no longer has (renamed or removed): there is
            // nowhere to fix it, only to drop it
            let discard = (issue.code == "unknown-param").then(|| issue.param.clone()).flatten().map(|name| {
                view! {
                    <button
                        type="button"
                        class="btn btn-small issue-discard"
                        data-param=name.clone()
                        on:click=move |_| {
                            let name = name.clone();
                            studio.update_spec(move |spec| {
                                spec.overrides.remove(&name);
                            });
                        }
                    >
                        {t!("Discard")}
                    </button>
                }
            });
            // Errors and warnings say "fix it"; a note only points at what it is about
            let fix = if discard.is_some() {
                None
            } else {
                catalog.as_ref().and_then(|c| issue_route(c, &issue)).map(|route| {
                    let text = if issue.severity == Severity::Info { t!("Go to it \u{2192}") } else { t!("Fix it \u{2192}") };
                    view! { <RouteLink route=route class="issue-fix">{text}</RouteLink> }
                })
            };
            let link = issue.url.clone().map(|url| {
                view! {
                    <a class="issue-doc" href=url target="_blank" rel="noopener noreferrer">
                        {t!("Read the document")}
                    </a>
                }
            });
            view! {
                <li class=class data-code=issue.code.clone()>
                    <strong>{label}</strong>
                    " "
                    {issue.message}
                    {link.map(|l| view! { " " {l} })}
                    {fix.map(|f| view! { " " {f} })}
                    {discard.map(|d| view! { " " {d} })}
                </li>
            }
        })
        .collect_view();
    view! { <ul class="issues">{items}</ul> }
}

/// The title row of a page: sticks to the top of the scrolling area
#[component]
pub fn PageHead(#[prop(into)] title: String, #[prop(optional)] children: Option<Children>) -> impl IntoView {
    view! {
        <div class="page-head">
            <h1>{title}</h1>
            <div class="page-actions">{children.map(|c| c())}</div>
        </div>
    }
}

/// The tooltip of a control: `what` it does and, while it cannot be used, why not (a control the
/// user cannot use always says why)
pub fn tip(what: &str, why: Option<String>) -> String {
    match why {
        Some(why) => t!("{what}: not possible now. {why}", what = what, why = why),
        None => what.to_string(),
    }
}

/// The button to the next step (disabled until that step can be opened)
#[component]
pub fn NextButton(from: Step) -> impl IntoView {
    let studio = use_studio();
    let next = from.next();
    next.map(|next| {
        let enabled = move || studio.step_enabled(next);
        view! {
            <a
                class="btn btn-primary"
                class:disabled=move || !enabled()
                href=Route::step(next).href()
                aria-disabled=move || (!enabled()).to_string()
                title=move || studio.step_blocked(next)
                on:click=move |ev| {
                    ev.prevent_default();
                    if enabled() {
                        studio.navigate(Route::step(next));
                    }
                }
            >
                <span class="next-word">{t!("Next: ")}</span>
                {next.label()}
                " \u{2192}"
            </a>
        }
    })
}

/// Whether the changes of the configuration reached the build (`Step::Review`) or the board
/// (`Step::Flash`), with a "Mark done" for what was done by hand: the app clears it by itself when
/// its helper builds or flashes (see `Studio::modified`)
#[component]
pub fn SyncStatus(step: Step) -> impl IntoView {
    let studio = use_studio();
    let status = move || {
        let modified = studio.modified(step);
        let (text, class) = match (modified, step) {
            (true, Step::Review) => (t!("The configuration changed since the last build: build it with the helper below, or mark it done once you built it by hand."), "warn-text"),
            (true, _) => (t!("The board does not run this configuration yet: flash it below, or mark it done once you flashed it by hand (an SD card, a drive, a probe)."), "warn-text"),
            (false, Step::Review) => (t!("Up to date: no change since the last build."), "ok"),
            (false, _) => (t!("Up to date: no change since the last flash."), "ok"),
        };
        let mark = modified.then(|| {
            let (id, mark) = match step {
                Step::Review => ("mark-built", t!("Mark done")),
                _ => ("mark-flashed", t!("Mark done")),
            };
            view! {
                <button
                    class="btn btn-small"
                    id=id
                    on:click=move |_| match step {
                        Step::Review => studio.mark_built_by_hand(),
                        _ => studio.mark_flashed_by_hand(),
                    }
                >
                    {mark}
                </button>
            }
        });
        view! {
            <span class=format!("small {class}")>{text}</span>
            {mark}
        }
    };
    view! { <div class="sync-status" id=format!("sync-{}", step.id())>{status}</div> }
}

/// An entry of a section index
#[derive(Clone, Debug, PartialEq)]
pub struct IndexEntry {
    pub id: String,
    pub label: String,
    /// A count shown next to the label (changes, enabled features...)
    pub badge: Option<String>,
    /// What the section does runs now (a spinner instead of the badge)
    pub busy: bool,
}

impl IndexEntry {
    pub fn new(id: impl Into<String>, label: String, badge: Option<String>) -> IndexEntry {
        IndexEntry { id: id.into(), label, badge, busy: false }
    }
}

/// The index of the sections of a long page: sticky beside them (above them on a phone), the
/// section at the top highlighted. Each entry is a route
#[component]
pub fn SectionIndex(step: Step, #[prop(into)] entries: Signal<Vec<IndexEntry>>) -> impl IntoView {
    let studio = use_studio();
    view! {
        <nav class="section-index" aria-label=t!("Sections")>
            <For each=move || entries.get() key=|e| (e.id.clone(), e.label.clone(), e.badge.clone(), e.busy) let:entry>
                {
                    let route = Route::section(step, &entry.id);
                    let anchor = format!("section-{}", entry.id);
                    let target = route.clone();
                    view! {
                        <a
                            href=route.href()
                            class:current=move || studio.section.get() == anchor
                            on:click=move |ev| {
                                ev.prevent_default();
                                studio.navigate(target.clone());
                            }
                        >
                            <span>{entry.label.clone()}</span>
                            {match entry.busy {
                                true => view! { <span class="spinner" role="status" aria-label=t!("Running")></span> }.into_any(),
                                false => entry.badge.clone().map(|b| view! { <span class="count">{b}</span> }).into_any(),
                            }}
                        </a>
                    }
                }
            </For>
        </nav>
    }
}

/// A choice card (board, purpose, kinematics) whose text can be selected and copied: a div acting as
/// a button (click, Enter or Space), which ignores the click that ends a text selection
#[component]
pub fn ChoiceCard(
    #[prop(into)] id: String,
    #[prop(into)] class: String,
    #[prop(into)] selected: Signal<bool>,
    #[prop(into, optional)] disabled: Signal<bool>,
    #[prop(into, optional)] title: String,
    on_pick: impl Fn() + Clone + Send + Sync + 'static,
    children: Children,
) -> impl IntoView {
    let (on_click, on_key) = (on_pick.clone(), on_pick);
    view! {
        <div
            id=id
            class=class
            role="button"
            tabindex=move || if disabled.get() { "-1" } else { "0" }
            title=(!title.is_empty()).then_some(title)
            class:selected=move || selected.get()
            aria-pressed=move || selected.get().to_string()
            aria-disabled=move || disabled.get().to_string()
            on:click=move |_| {
                if !disabled.get_untracked() && !crate::glue::has_text_selection() {
                    on_click();
                }
            }
            on:keydown=move |ev| {
                if !disabled.get_untracked() && (ev.key() == "Enter" || ev.key() == " ") {
                    ev.prevent_default();
                    on_key();
                }
            }
        >
            {children()}
        </div>
    }
}

/// A link to a route inside the app (keeps the history, scrolls even if already there)
#[component]
pub fn RouteLink(
    route: Route,
    #[prop(optional, into)] class: String,
    /// The hover text
    #[prop(optional, into)]
    title: Option<String>,
    children: Children,
) -> impl IntoView {
    let studio = use_studio();
    let href = route.href();
    view! {
        <a
            class=class
            title=title
            href=href
            on:click=move |ev| {
                ev.prevent_default();
                studio.navigate(route.clone());
            }
        >
            {children()}
        </a>
    }
}
