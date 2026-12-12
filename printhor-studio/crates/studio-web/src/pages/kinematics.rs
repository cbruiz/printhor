//! Step 3: how the motors move the tool (Cartesian, Core-XY, delta, anthropomorphic legs).

use leptos::prelude::*;
use studio_core::catalog::Maturity;
use studio_core::machine::{self, Kinematics, Support};

use crate::app::use_studio;
use crate::footprint_ui::footprint_fact;
use crate::icons::kinematics_icon;
use crate::pages::{ChoiceCard, NextButton, PageHead};
use crate::route::Step;

#[component]
pub fn KinematicsPage() -> impl IntoView {
    let studio = use_studio();
    let cards = move || {
        let catalog = studio.catalog.get()?;
        let spec = studio.spec.get()?;
        let purpose = spec.effective_purpose(&catalog)?;
        let current = spec.resolve(&catalog).ok()?.kinematics();
        Some(
            Kinematics::ALL
                .into_iter()
                .map(|kinematics| {
                    let support = machine::kinematics_support(&catalog, &spec, kinematics);
                    let fits = purpose.kinematics().contains(&kinematics);
                    let implemented = kinematics.maturity() > Maturity::Todo;
                    let reason = if !implemented {
                        Some(t!("Not implemented in printhor yet (the transformation is a TODO)."))
                    } else if !fits {
                        Some(t!("Not used by a {purpose}.", purpose = purpose.label().to_lowercase()))
                    } else if let Support::Unsupported(missing) = &support {
                        Some(t!("Not on this board: {missing}.", missing = missing.join(", ")))
                    } else {
                        None
                    };
                    let enabled = reason.is_none();
                    let selected = current == kinematics;
                    let what_if = enabled
                        .then(|| {
                            let mut what_if = spec.clone();
                            what_if.set_kinematics(&catalog, kinematics);
                            studio.estimate_of(&what_if)
                        })
                        .flatten();
                    let failed = what_if.as_ref().is_some_and(|e| !e.failing.is_empty());
                    let size = what_if.map(|e| footprint_fact(&e));
                    let maturity_label = if failed { t!("Did not build") } else { kinematics.maturity().label() };
                    let feature = match kinematics.feature() {
                        Some(f) => view! { <code class="tag">{f}</code> }.into_any(),
                        None => view! { <span class="muted">{t!("none (printhor's default)")}</span> }.into_any(),
                    };
                    let maturity_class = if failed {
                        "badge badge-error".to_string()
                    } else {
                        format!("badge status-{:?}", kinematics.maturity()).to_lowercase()
                    };
                    let catalog = catalog.clone();
                    view! {
                        <ChoiceCard
                            id=format!("kinematics-{}", kinematics.id())
                            class="card choice-card"
                            selected=Signal::derive(move || selected)
                            disabled=Signal::derive(move || !enabled && !selected)
                            title=reason.clone().filter(|_| !selected).unwrap_or_default()
                            on_pick=move || studio.update_spec(|s| s.set_kinematics(&catalog, kinematics))
                        >
                            <span class="choice-icon" aria-hidden="true">{kinematics_icon(kinematics)}</span>
                            <span class="choice-title">
                                {kinematics.label()}
                                <span class=maturity_class>{maturity_label}</span>
                            </span>
                            <span class="muted small">{kinematics.description()}</span>
                            <dl class="facts">
                                <dt>{t!("Feature")}</dt>
                                <dd class="tags">{feature}</dd>
                                {size}
                            </dl>
                            {reason.map(|r| view! { <span class="note small">{r}</span> })}
                        </ChoiceCard>
                    }
                })
                .collect_view(),
        )
    };
    view! {
        <PageHead title=Step::Kinematics.label()>
            <NextButton from=Step::Kinematics />
        </PageHead>
        <section class="panel" id="section-kinematics" data-spy>
            <header class="panel-head">
                <h2>{t!("How do the motors move the tool?")}</h2>
            </header>
            <div class="panel-body">
                <p class="muted intro">
                    {t!("printhor compiles one kinematics. The schematic above follows your choice: the frame, the belts or \
                     the legs.")}
                </p>
                <div class="grid grid-choices">{cards}</div>
            </div>
        </section>
    }
}
