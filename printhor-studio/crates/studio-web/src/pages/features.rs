//! Step 4: tools and the other firmware features, on top of the profile, the purpose and the
//! kinematics (those are locked here: cargo features only add, and the earlier steps own them).

use leptos::prelude::*;
use std::collections::BTreeMap;
use studio_core::catalog::{FIRMWARE_CRATE, FeatureGroup, ParamValue, ResourceKind};
use studio_core::features;
use studio_core::footprint::{Cost, Estimate};
use studio_core::machine::{self, Precision};
use studio_core::validate::{self, Severity};

use crate::app::use_studio;
use crate::footprint_ui::{FootprintMeters, cost_badge};
use crate::pages::{IndexEntry, Issues, NextButton, PageHead, RouteLink, SectionIndex};
use crate::route::{Route, Step};

/// The groups of this page, in order: tools first. The board, machine and kinematics features
/// belong to the earlier steps
const GROUPS: [(FeatureGroup, bool); 11] = [
    (FeatureGroup::Tools, false),
    // Each axis costs RAM (per-axis state in the motion queues): shown with its measured cost
    (FeatureGroup::Axes, false),
    (FeatureGroup::Thermal, false),
    (FeatureGroup::Motion, false),
    (FeatureGroup::Peripherals, false),
    (FeatureGroup::Storage, false),
    (FeatureGroup::Communication, false),
    (FeatureGroup::Compatibility, false),
    (FeatureGroup::Precision, false),
    (FeatureGroup::Diagnostics, true),
    (FeatureGroup::Development, true),
];

/// The route id of a group (its serialized name)
pub fn group_id(group: FeatureGroup) -> String {
    serde_json::to_value(group).ok().and_then(|v| v.as_str().map(str::to_string)).unwrap_or_default()
}

#[derive(Clone, Debug, PartialEq)]
enum Lock {
    None,
    Profile,
    Purpose,
    Implied,
    /// Set by the studio from what requires it (the SD over SPI), on or off
    Automatic,
}

/// Why a feature cannot be switched (the tooltip of its switch), if it cannot
fn lock_reason(lock: &Lock) -> Option<String> {
    match lock {
        Lock::Profile => Some(t!("Mandatory in the profile of the board (read-only)")),
        Lock::Purpose => Some(t!("Required by the purpose or the kinematics: change them in their step")),
        Lock::Implied => Some(t!("Another feature enabled requires it (read-only)")),
        Lock::Automatic => Some(t!("Set by the studio: on with the SD card, off without it (read-only)")),
        Lock::None => None,
    }
}

/// The state of a feature in the configuration
#[derive(Clone, Debug, PartialEq)]
struct RowState {
    enabled: bool,
    lock: Lock,
    /// The measured cost of adding it to this profile
    cost: Option<Cost>,
    /// On by default in the profile (it can be switched off)
    default: bool,
    /// Why it does not build on this board (declared by the board crate, not working yet)
    broken: Option<String>,
    /// An enabled feature it conflicts with: switching it on would break the build
    clash: Option<String>,
}

/// A group of the page and its features (name, description): what the page is made of. It depends
/// on the catalog and the advanced switch only, so toggling a feature never rebuilds the page: the
/// rows read their state ([RowState]) and update in place
#[derive(Clone, Debug, PartialEq)]
struct GroupShape {
    group: FeatureGroup,
    features: Vec<(String, String)>,
    /// Features of the group left for the advanced view
    hidden: usize,
}

#[component]
pub fn FeaturesPage() -> impl IntoView {
    let studio = use_studio();
    let shape = Memo::new(move |_| {
        let Some(catalog) = studio.catalog.get() else { return Vec::new() };
        let advanced = studio.advanced.get();
        let purpose = studio.purpose();
        // What the advanced view keeps for this board and purpose; an enabled feature always shows
        let Some((board, enabled)) = studio.with_resolved(|r| {
            let enabled: Vec<String> = catalog.features.iter().filter(|f| r.has_feature(&f.name)).map(|f| f.name.clone()).collect();
            (r.board.clone(), enabled)
        }) else {
            return Vec::new();
        };
        let visible = |name: &str| advanced || enabled.iter().any(|e| e == name) || !machine::feature_is_advanced(&board, purpose, name);
        GROUPS
            .into_iter()
            .filter(|(_, adv)| advanced || !adv)
            .filter_map(|(group, _)| {
                // The native backend's own features are never offered for a board
                let all: Vec<&studio_core::catalog::Feature> = catalog
                    .features
                    .iter()
                    .filter(|f| f.group == group && (enabled.iter().any(|e| e == &f.name) || !machine::feature_is_hidden(&board, &f.name)))
                    .collect();
                let features: Vec<(String, String)> =
                    all.iter().filter(|f| visible(&f.name)).map(|f| (f.name.clone(), f.description.clone())).collect();
                let hidden = all.len() - features.len();
                (!features.is_empty()).then_some(GroupShape { group, features, hidden })
            })
            .collect::<Vec<_>>()
    });
    let states = Memo::new(move |_| {
        let mut out = BTreeMap::new();
        let Some(catalog) = studio.catalog.get() else { return out };
        let Some(spec) = studio.spec.get() else { return out };
        let Some(profile) = catalog.board(&spec.board).and_then(|b| b.profile(&spec.profile)) else { return out };
        let Ok(locked) = features::resolve(&catalog.crates, FIRMWARE_CRATE, &profile.features) else { return out };
        let Ok(current) = spec.resolve(&catalog) else { return out };
        let fine = current.fine_grained();
        let footprint = studio.footprint.get();
        for f in &catalog.features {
            let enabled = current.has_feature(&f.name);
            let extra = spec.extra_features.contains(&f.name);
            let lock = if fine {
                // The board alone is always on; the purpose and the kinematics own theirs; a feature
                // another one brings (the SPI of an SD card) is read-only; the rest is free
                if current.is_automatic(&f.name) {
                    Lock::Automatic
                } else if enabled && current.is_purpose_feature(&f.name) {
                    Lock::Purpose
                } else if enabled && current.is_profile_required(&f.name) {
                    Lock::Profile
                } else if enabled && !current.is_chosen(&f.name) {
                    Lock::Implied
                } else {
                    Lock::None
                }
            } else if locked.has(FIRMWARE_CRATE, &f.name) {
                Lock::Profile
            } else if extra && current.is_purpose_feature(&f.name) {
                Lock::Purpose
            } else if enabled && !extra {
                Lock::Implied
            } else {
                Lock::None
            };
            let default = fine && current.is_profile_default(&f.name);
            let cost = match lock {
                Lock::None | Lock::Purpose if !default => footprint.as_ref().and_then(|fp| fp.feature_cost(&catalog, &spec.profile, &f.name)),
                _ => None,
            };
            let broken = current.board.broken_features.get(&f.name).map(|r| studio_core::i18n::tr(r));
            let clash = (!enabled).then(|| f.conflicts.iter().find(|c| current.has_feature(c)).cloned()).flatten();
            out.insert(f.name.clone(), RowState { enabled, lock, cost, default, broken, clash });
        }
        out
    });
    let estimate = Memo::new(move |_| studio.estimate());
    let entries = Signal::derive(move || {
        let states = states.get();
        shape
            .get()
            .iter()
            .map(|g| {
                let on = g.features.iter().filter(|(n, _)| states.get(n).is_some_and(|s| s.enabled)).count();
                IndexEntry::new(group_id(g.group), g.group.label(), (on > 0).then(|| on.to_string()))
            })
            .chain(std::iter::once(IndexEntry::new("glossary", t!("Pins and peripherals"), None)))
            .collect()
    });
    let issues = move || {
        let catalog = studio.catalog.get()?;
        let spec = studio.spec.get()?;
        let mut found: Vec<_> = validate::validate(&catalog, &spec)
            .into_iter()
            .filter(|i| i.severity == Severity::Error && i.param.is_none())
            .collect();
        found.extend(studio.footprint_issues().into_iter().filter(|i| i.severity == Severity::Warning));
        (!found.is_empty()).then(|| view! { <Issues issues=found /> })
    };
    view! {
        <PageHead title=Step::Features.label()>
            <NextButton from=Step::Features />
        </PageHead>
        <div class="with-index">
            <SectionIndex step=Step::Features entries=entries />
            <div class="sections">
                <p class="muted intro">
                    {t!("Features on top of the board profile. Those of the profile, the purpose and the kinematics are locked \
                     (change them in their step); \u{201c}implied\u{201d} ones come with another feature.")}
                </p>
                <FootprintMeters compact=true />
                {issues}
                <For
                    each=move || shape.get()
                    // A group whose list changes (the advanced switch) is drawn again
                    key=|g| format!("{}:{}:{}", group_id(g.group), g.hidden, g.features.iter().map(|(n, _)| n.as_str()).collect::<Vec<_>>().join(","))
                    let:group
                >
                    {
                        let id = group_id(group.group);
                        let hidden = group.hidden;
                        let body = if group.group == FeatureGroup::Precision {
                            view! { <PrecisionPicker /> }.into_any()
                        } else {
                            let rows = group
                                .features
                                .into_iter()
                                .map(|(name, description)| view! { <FeatureRow name=name description=description states=states estimate=estimate /> })
                                .collect_view();
                            // The extruders, the first of the tools
                            let extruders = (group.group == FeatureGroup::Tools).then(|| view! { <ExtrudersPicker /> });
                            view! { {extruders}<ul class="features">{rows}</ul> }.into_any()
                        };
                        view! {
                            <section class="panel" id=format!("section-{id}") data-spy>
                                <header class="panel-head">
                                    <h2>{group.group.label()}</h2>
                                </header>
                                <div class="panel-body">
                                    {body}
                                    {(hidden > 0).then(|| view! {
                                        <p class="muted small hidden-note">
                                            {t!("{n} more in the advanced view (header switch).", n = hidden)}
                                        </p>
                                    })}
                                </div>
                            </section>
                        }
                    }
                </For>
                <Glossary />
            </div>
        </div>
    }
}

/// The number of extruders (`NUM_EXTRUDERS`): up to the ones the board drives, with an E axis
#[component]
fn ExtrudersPicker() -> impl IntoView {
    let studio = use_studio();
    // (extruders, at most, the default)
    let info = move || {
        studio
            .with_resolved(|r| {
                let default = r.catalog.param("NUM_EXTRUDERS").and_then(|p| r.default_value(p));
                let default = match default {
                    Some(ParamValue::Scalar(text)) => text.trim().parse::<usize>().unwrap_or(1),
                    _ => 1,
                };
                r.has_feature("with-e-axis").then(|| (r.extruders(), r.board.max_extruders.max(1) as usize, default))
            })
            .flatten()
    };
    let issues = move || {
        let catalog = studio.catalog.get()?;
        let spec = studio.spec.get()?;
        let found: Vec<_> = validate::validate(&catalog, &spec)
            .into_iter()
            .filter(|i| i.severity == Severity::Error && i.param.as_deref() == Some("NUM_EXTRUDERS"))
            .collect();
        (!found.is_empty()).then(|| view! { <Issues issues=found /> })
    };
    move || {
        info().map(|(n, max, default)| {
            let note = match max {
                1 => t!("This board drives one extruder."),
                _ => t!(
                    "Up to {max} on this board (Incubation beyond one): T0, T1... with an E driver and a hot-end each. The thermistor and the PID of each hot-end: Parameters, Heaters and thermistors.",
                    max = max
                ),
            };
            view! {
                <div class="extruders-picker" id="extruders-picker">
                    <div class="row-actions">
                        <label for="features-extruders">{t!("Extruders")}</label>
                        <select
                            id="features-extruders"
                            prop:disabled=max <= 1 && n <= 1
                            title=(max <= 1 && n <= 1).then(|| t!("This board drives one extruder."))
                            on:change=move |ev| {
                                if let Ok(k) = event_target_value(&ev).parse::<usize>() {
                                    studio.update_spec(|s| match k == default {
                                        true => {
                                            s.overrides.remove("NUM_EXTRUDERS");
                                        }
                                        false => {
                                            s.overrides.insert("NUM_EXTRUDERS".into(), ParamValue::Scalar(k.to_string()));
                                        }
                                    });
                                }
                            }
                        >
                            {(1..=max.max(n)).map(|k| view! { <option value=k.to_string() selected=k == n>{k}</option> }).collect_view()}
                        </select>
                        <span class="muted small">{note}</span>
                    </div>
                    {issues}
                </div>
            }
        })
    }
}

/// The glossary of the board: the pins, timers, DMA channels and peripherals its code takes, and
/// the features that take them. Fixed by the board code: not configurable here yet
#[component]
fn Glossary() -> impl IntoView {
    let studio = use_studio();
    move || {
        let catalog = studio.catalog.get()?;
        let board_id = studio.spec.with(|s| s.as_ref().map(|s| s.board.clone()))?;
        let uses: Vec<studio_core::catalog::PeripheralUse> = catalog.peripherals_of(&board_id).into_iter().cloned().collect();
        let board_label = catalog.board(&board_id).map(|b| b.label.clone()).unwrap_or_default();
        // What a feature is, for its hover
        let feature_hint = |f: &str| {
            let description = catalog.feature(f).map(|x| studio_core::i18n::tr(&x.description)).unwrap_or_default();
            if description.is_empty() { f.to_string() } else { format!("{f}: {description}") }
        };
        let feature_link = |f: &String| {
            let route = Route { step: Step::Features, section: Some(group_id(catalog.feature(f).map(|x| x.group).unwrap_or(FeatureGroup::Peripherals))), item: Some(f.clone()), axis: None };
            let text = f.clone();
            let hint = feature_hint(f);
            view! { <RouteLink route=route class="glossary-feature" title=hint><code>{text}</code></RouteLink> }
        };
        // What a resource does and what switches it on, for its label and hover
        let function_of = |u: &studio_core::catalog::PeripheralUse| catalog.resource_function(&board_id, u);
        let resource_hint = |u: &studio_core::catalog::PeripheralUse| {
            let kind = ResourceKind::of(&u.resource).label();
            let function = function_of(u);
            let by = if u.features.is_empty() {
                t!("Always taken by the board.")
            } else {
                t!("Taken with {features}.", features = u.features.join(", "))
            };
            if function.is_empty() { format!("{} ({kind}). {by}", u.resource) } else { format!("{} ({kind}): {function}. {by}", u.resource) }
        };
        let kinds = [ResourceKind::Pin, ResourceKind::Timer, ResourceKind::Dma, ResourceKind::Peripheral]
            .into_iter()
            .map(|k| view! { <dt>{k.label()}</dt><dd>{k.description()}</dd> })
            .collect_view();
        let rows = uses
            .iter()
            .map(|u| {
                let used_by = if u.features.is_empty() {
                    view! { <span class="muted">{t!("the board (always)")}</span> }.into_any()
                } else {
                    u.features.iter().map(|f| view! { {feature_link(f)} " " }).collect_view().into_any()
                };
                let function = function_of(u);
                view! {
                    <tr id=format!("glossary-{}", u.resource) title=resource_hint(u)>
                        <th scope="row"><code>{u.resource.clone()}</code></th>
                        <td class="muted">{ResourceKind::of(&u.resource).label()}</td>
                        <td>{if function.is_empty() { "\u{2014}".to_string() } else { function }}</td>
                        <td>{used_by}</td>
                    </tr>
                }
            })
            .collect_view();
        // By feature: where the "pins" link of a feature leads. Each resource with what it does
        let mut by_feature: BTreeMap<String, Vec<&studio_core::catalog::PeripheralUse>> = BTreeMap::new();
        for u in &uses {
            for f in &u.features {
                by_feature.entry(f.clone()).or_default().push(u);
            }
        }
        let features = by_feature
            .into_iter()
            .map(|(f, resources)| {
                let chips = resources
                    .into_iter()
                    .map(|u| {
                        let function = function_of(u);
                        view! {
                            <span class="glossary-chip" title=resource_hint(u)>
                                <code>{u.resource.clone()}</code>
                                {(!function.is_empty()).then(|| view! { <span class="glossary-function">{function}</span> })}
                            </span>
                        }
                    })
                    .collect_view();
                let description = catalog.feature(&f).map(|x| studio_core::i18n::tr(&x.description)).unwrap_or_default();
                view! {
                    <li id=format!("glossary-use-{f}")>
                        <div class="glossary-use-head">
                            {feature_link(&f)}
                            <span class="muted">{description}</span>
                        </div>
                        <div class="glossary-chips">{chips}</div>
                    </li>
                }
            })
            .collect_view();
        Some(view! {
            <section class="panel" id="section-glossary" data-spy aria-labelledby="glossary-title">
                <header class="panel-head">
                    <h2 id="glossary-title">{t!("Pins and peripherals")}</h2>
                </header>
                <div class="panel-body glossary">
                    <p class="note small">
                        {t!(
                            "The resources of the microcontroller the code of the {board} takes, and the features that take \
                             them. They are fixed by the board code: not configurable here yet. Moving one needs programming, \
                             or a fork of the board crate.",
                            board = board_label
                        )}
                    </p>
                    <dl class="facts glossary-kinds">{kinds}</dl>
                    <h3>{t!("By feature")}</h3>
                    <ul class="glossary-features small">{features}</ul>
                    <h3>{t!("By resource")}</h3>
                    <table class="breakdown glossary-table">
                        <caption class="visually-hidden">{t!("Resources of the board and the features that take them")}</caption>
                        <thead>
                            <tr>
                                <th scope="col">{t!("Resource")}</th>
                                <th scope="col">{t!("Kind")}</th>
                                <th scope="col">{t!("Function")}</th>
                                <th scope="col">{t!("Taken by")}</th>
                            </tr>
                        </thead>
                        <tbody>{rows}</tbody>
                    </table>
                </div>
            </section>
        })
    }
}

/// One feature: its switch, badges and cost follow the configuration without being re-created
#[component]
fn FeatureRow(
    name: String,
    description: String,
    states: Memo<BTreeMap<String, RowState>>,
    estimate: Memo<Option<Estimate>>,
) -> impl IntoView {
    let studio = use_studio();
    let state = {
        let name = name.clone();
        Memo::new(move |_| states.with(|s| s.get(&name).cloned()))
    };
    let enabled = move || state.with(|s| s.as_ref().is_some_and(|s| s.enabled));
    let lock = move || state.with(|s| s.as_ref().map(|s| s.lock.clone()).unwrap_or(Lock::None));
    let toggle = {
        let name = name.clone();
        move |on: bool| {
            let Some(catalog) = studio.catalog.get_untracked() else { return };
            studio.update_spec(|spec| spec.set_feature(&catalog, &name, on))
        }
    };
    let badge = move || {
        let s = state.get()?;
        let title = lock_reason(&s.lock).unwrap_or_else(|| t!("On by default in the profile; it can be switched off"));
        let (text, route) = match s.lock {
            Lock::Profile => (t!("profile"), Some(Route::step(Step::Purpose))),
            Lock::Purpose => (t!("purpose"), Some(Route::step(Step::Purpose))),
            Lock::Implied => (t!("required"), None),
            Lock::Automatic => (t!("automatic"), None),
            Lock::None if s.default => (t!("profile"), None),
            Lock::None => return None,
        };
        Some(match route {
            Some(route) => view! { <RouteLink route=route class="badge badge-link">{text}</RouteLink> }.into_any(),
            None => view! { <span class="badge" title=title>{text}</span> }.into_any(),
        })
    };
    // It would not build: not working on this board, or conflicting with a feature enabled
    let warning = move || {
        let s = state.get()?;
        if let Some(reason) = s.broken {
            return Some(view! { <span class="badge badge-error" title=reason>{t!("does not build on this board")}</span> }.into_any());
        }
        s.clash.map(|other| {
            view! {
                <span class="badge badge-warn" title=t!("printhor declares them incompatible: the build fails (compile_error!) and the checks refuse it")>
                    {t!("incompatible with {feature}: the build fails", feature = other)}
                </span>
            }
            .into_any()
        })
    };
    // Its size. Not for a feature the board does not build: the badge above says it already (a
    // measured build that failed would say it twice)
    let cost = {
        let name = name.clone();
        move || {
            let s = state.get()?;
            (matches!(s.lock, Lock::None | Lock::Purpose) && s.broken.is_none())
                .then(|| estimate.with(|e| cost_badge(&name, s.cost.clone(), e.as_ref(), s.enabled)))
        }
    };
    // Its pins, timers, DMA channels or peripherals: a link to the glossary of the board
    let pins = {
        let name = name.clone();
        move || {
            let catalog = studio.catalog.get()?;
            let board = studio.spec.with(|s| s.as_ref().map(|s| s.board.clone()))?;
            catalog.feature_uses_peripherals(&board, &name).then(|| {
                let route = Route { step: Step::Features, section: Some("glossary".into()), item: Some(format!("use-{name}")), axis: None };
                // The hover: each resource it takes, with what it does
                let hint = catalog
                    .peripherals_of(&board)
                    .into_iter()
                    .filter(|u| u.features.contains(&name))
                    .map(|u| {
                        let function = catalog.resource_function(&board, u);
                        if function.is_empty() { u.resource.clone() } else { format!("{} \u{2014} {function}", u.resource) }
                    })
                    .collect::<Vec<_>>()
                    .join("\n");
                let name = name.clone();
                view! {
                    <RouteLink route=route class="glossary-link" title=hint>
                        {t!("pins")}
                        <span class="visually-hidden">{t!(" of {feature} in the glossary", feature = name)}</span>
                    </RouteLink>
                }
            })
        }
    };
    view! {
        <li class="feature" class:on=enabled id=format!("feature-{name}")>
            <label title=move || lock_reason(&lock())>
                <input
                    type="checkbox"
                    class="switch"
                    name=format!("feature-{name}")
                    prop:checked=enabled
                    prop:disabled=move || lock() != Lock::None
                    on:change=move |ev| toggle(event_target_checked(&ev))
                />
                <code>{name.clone()}</code>
                {badge}
                {warning}
                {cost}
            </label>
            {pins}
            {(!description.is_empty()).then(|| view! { <p class="muted small">{studio_core::i18n::tr(&description)}</p> })}
        </li>
    }
}

/// The numeric precision as a choice of five: printhor compiles the highest one enabled, so the
/// profile's precision is the floor. Qfplib-M0's only on a Cortex-M0/M0+
#[component]
fn PrecisionPicker() -> impl IntoView {
    let studio = use_studio();
    move || {
        let catalog = studio.catalog.get()?;
        let spec = studio.spec.get()?;
        let resolved = spec.resolve(&catalog).ok()?;
        let current = resolved.precision();
        let floor = machine::precision_floor(&catalog, &spec);
        let profile_default: Vec<Precision> =
            Precision::ALL.into_iter().filter(|p| floor.is_none() && resolved.is_profile_default(p.feature())).collect();
        let footprint = studio.footprint.get();
        let estimate = studio.estimate();
        let board = catalog.board(&spec.board).cloned();
        let choices = Precision::ALL
            .into_iter()
            .map(|precision| {
                let below = floor.is_some_and(|f| precision < f);
                let elsewhere = board.as_ref().is_some_and(|b| !precision.runs_on(b)) && current != Some(precision);
                let selected = current == Some(precision);
                let is_floor = floor == Some(precision) || profile_default.contains(&precision);
                let cost = if is_floor {
                    view! { <span class="cost cost-tiny">{t!("the profile's")}</span> }.into_any()
                } else if below {
                    view! { <span class="cost cost-unknown">{t!("below the profile's")}</span> }.into_any()
                } else if elsewhere {
                    view! { <span class="cost cost-unknown">{t!("Cortex-M0/M0+ only")}</span> }.into_any()
                } else {
                    cost_badge(
                        precision.feature(),
                        footprint.as_ref().and_then(|fp| fp.feature_cost(&catalog, &spec.profile, precision.feature())),
                        estimate.as_ref(),
                        selected,
                    )
                };
                let catalog = catalog.clone();
                let demanding = precision.demanding();
                view! {
                    <button
                        id=format!("precision-{}", precision.feature())
                        class:demanding=demanding
                        class="card choice-card precision"
                        class:selected=selected
                        aria-pressed=selected.to_string()
                        prop:disabled=below || elsewhere
                        title=if below {
                            t!("The profile compiles a higher precision: cargo features only add")
                        } else if elsewhere {
                            t!("Qfplib-M0 is written for the Cortex-M0/M0+: it does not build for this board")
                        } else {
                            String::new()
                        }
                        on:click=move |_| studio.update_spec(|s| s.set_precision(&catalog, precision))
                    >
                        <span class="choice-title">{precision.label()} {cost}</span>
                        {demanding.then(|| view! { <span class="badge badge-warn">{t!("High-performance boards only")}</span> })}
                        {precision.gpl().then(|| view! { <span class="badge badge-warn">{t!("GPL v2")}</span> })}
                        <code class="small">{precision.feature()}</code>
                        <span class="muted small">{precision.description()}</span>
                    </button>
                }
            })
            .collect_view();
        // Only when a demanding precision is chosen (the badges of the cards warn beforehand)
        let warning = board.filter(|b| !b.is_high_performance() && current.is_some_and(|p| p.demanding())).map(|b| {
            view! {
                <p class="note small precision-warning" id="precision-warning" role="note">
                    <strong>{t!("64-bit float and 128-bit fixed point are only suitable for high-performance boards")}</strong>
                    " "
                    {t!(
                        "(double precision in hardware, or a host computer). On the {mcu} of this board they are emulated \
                         in software: the firmware gets much slower and bigger, and the motion may not keep up. Keep \
                         32-bit float.",
                        mcu = b.mcu
                    )}
                </p>
            }
        });
        Some(view! {
            {warning}
            <p class="muted small intro">
                {if floor.is_some() {
                    t!("printhor compiles the highest precision enabled (128-bit fixed point > 64-bit float > 64-bit \
                     fixed point > 32-bit float with Qfplib-M0 > 32-bit float): the profile's precision can be raised, \
                     not lowered.")
                } else {
                    t!("printhor compiles one numeric precision: the build enables only the one chosen here.")
                }}
            </p>
            <div class="grid grid-choices">{choices}</div>
        })
    }
}
