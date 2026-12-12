//! Step 2: what the machine does (FDM printer, CNC, laser, robot). It picks the board profile and
//! adds the features the purpose needs.

use leptos::prelude::*;
use studio_core::machine::{self, Purpose, Support};

use crate::app::use_studio;
use crate::footprint_ui::footprint_fact;
use crate::icons::purpose_icon;
use crate::pages::{ChoiceCard, NextButton, PageHead};
use crate::route::Step;

#[component]
pub fn PurposePage() -> impl IntoView {
    let studio = use_studio();
    let cards = move || {
        let catalog = studio.catalog.get()?;
        let spec = studio.spec.get()?;
        let board = catalog.board(&spec.board)?.clone();
        let chosen = spec.effective_purpose(&catalog);
        Some(
            Purpose::ALL
                .into_iter()
                .map(|purpose| {
                    let support = machine::purpose_support(&catalog, &board, purpose);
                    let profile = studio_core::i18n::tr(&machine::profile_for(&catalog, &board, purpose).label);
                    let extra = machine::purpose_extra_features(&catalog, &board, purpose);
                    let (badge_class, badge, note) = match &support {
                        Support::Profile => ("badge badge-ok", t!("Supported"), None),
                        Support::Features(_) => (
                            "badge badge-warn",
                            t!("Experimental"),
                            Some(t!("No profile of this board is made for it: the features below are added on top. It builds, but nobody tested it on this board.")),
                        ),
                        Support::Unsupported(missing) => (
                            "badge badge-error",
                            t!("Not on this board"),
                            Some(t!("The board crate does not implement: {missing}.", missing = missing.join(", "))),
                        ),
                    };
                    let supported = support.is_supported();
                    let selected = chosen == Some(purpose);
                    let what_if = supported
                        .then(|| {
                            let mut what_if = spec.clone();
                            what_if.set_purpose(&catalog, purpose);
                            studio.estimate_of(&what_if)
                        })
                        .flatten();
                    // A measured build of this choice failed: say so instead of "it builds"
                    let failed = what_if.as_ref().is_some_and(|e| !e.failing.is_empty());
                    let (badge_class, badge, note) = if failed {
                        ("badge badge-error", t!("Did not build"), None)
                    } else {
                        (badge_class, badge, note)
                    };
                    let size = what_if.map(|e| footprint_fact(&e));
                    let catalog = catalog.clone();
                    let adds = if extra.is_empty() {
                        view! { <span class="muted">{t!("nothing: the profile has it all")}</span> }.into_any()
                    } else {
                        extra.iter().map(|f| view! { <code class="tag">{f.clone()}</code> }).collect_view().into_any()
                    };
                    view! {
                        <ChoiceCard
                            id=format!("purpose-{}", purpose.id())
                            class="card choice-card"
                            selected=Signal::derive(move || selected)
                            disabled=Signal::derive(move || !supported)
                            title=note.clone().filter(|_| !supported).unwrap_or_default()
                            on_pick=move || studio.update_spec(|s| s.set_purpose(&catalog, purpose))
                        >
                            <span class="choice-icon" aria-hidden="true">{purpose_icon(purpose)}</span>
                            <span class="choice-title">
                                {purpose.label()}
                                // One per line when they do not fit beside each other
                                <span class="choice-badges">
                                    <span class=badge_class>{badge}</span>
                                    {purpose.maturity().map(|m| view! {
                                        <span class=format!("badge status-{:?}", m).to_lowercase()>{m.label()}</span>
                                    })}
                                    {purpose.incomplete().then(|| view! { <span class="badge badge-warn">{t!("Incomplete")}</span> })}
                                </span>
                            </span>
                            <span class="muted small">{purpose.description()}</span>
                            <dl class="facts">
                                <dt>{t!("Profile")}</dt>
                                <dd>{profile}</dd>
                                <dt>{t!("Adds")}</dt>
                                <dd class="tags">{adds}</dd>
                                {size}
                            </dl>
                            {note.map(|n| view! { <span class="note small">{n}</span> })}
                        </ChoiceCard>
                    }
                })
                .collect_view(),
        )
    };
    view! {
        <PageHead title=Step::Purpose.label()>
            <NextButton from=Step::Purpose />
        </PageHead>
        <section class="panel" id="section-purpose" data-spy>
            <header class="panel-head">
                <h2>{t!("What does the machine do?")}</h2>
            </header>
            <div class="panel-body">
                <p class="muted intro">
                    {t!("The purpose picks the board profile and the features it needs (extruder and heaters, spindle, \
                     laser, legs). Changing it later replaces those features and keeps your other choices.")}
                </p>
                <div class="grid grid-choices">{cards}</div>
            </div>
        </section>
    }
}
