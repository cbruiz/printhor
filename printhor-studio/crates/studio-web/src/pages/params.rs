//! Step 5: build-time parameters, in panels that follow the machine (see `studio_core::layout`):
//! per-axis values in a matrix whose columns are always X, Y, Z, E..., scalars as label · input ·
//! unit rows. Defaults come from the selected board and features; edits are highlighted, with a
//! reset per row and per panel, and the checks of each panel next to it.

use leptos::prelude::*;
use std::collections::{BTreeMap, BTreeSet};
use studio_core::catalog::{ParamKind, ParamValue};
use studio_core::footprint::Slope;
use studio_core::layout::{self, Columns, Derived, PANELS, Panel, Row};
use studio_core::settings::runtime_code;
use studio_core::spec::{check_value, parse_number};
use studio_core::validate;

use crate::app::{Studio, use_studio};
use crate::footprint_ui::{FootprintMeters, slope_chip};
use crate::pages::{IndexEntry, Issues, NextButton, PageHead, SectionIndex};
use crate::route::Step;

/// A parameter of this build, with what its inputs need
#[derive(Clone, Debug, PartialEq)]
struct Info {
    name: String,
    label: String,
    unit: Option<String>,
    ty: String,
    default: ParamValue,
    help: Option<String>,
    docs: String,
    runtime: Option<&'static str>,
    from_config: bool,
    /// Measured cost per unit (the parameters that size a buffer or a queue)
    slope: Option<Slope>,
}

impl Info {
    fn default_scalar(&self) -> String {
        match &self.default {
            ParamValue::Scalar(v) => v.clone(),
            ParamValue::Vector(_) => String::new(),
        }
    }

    fn default_axis(&self, axis: &str) -> Option<String> {
        match &self.default {
            ParamValue::Vector(values) => values.get(axis).cloned(),
            ParamValue::Scalar(_) => None,
        }
    }

    fn help_text(&self) -> Option<String> {
        self.help.clone().or_else(|| studio_core::catalog::docs_summary(&self.docs).map(|s| studio_core::i18n::tr(&s)))
    }
}

#[derive(Clone, Debug, PartialEq)]
enum RowView {
    Vector(Info),
    Cells {
        label: &'static str,
        cells: Vec<(String, Info)>,
        choices: Option<(&'static str, &'static str)>,
        notes: Vec<(String, String)>,
    },
    Derived(Derived),
}

#[derive(Clone, Debug, PartialEq)]
struct PanelView {
    panel: &'static Panel,
    /// (key, title)
    columns: Vec<(String, String)>,
    rows: Vec<RowView>,
    scalars: Vec<Info>,
    names: Vec<String>,
    /// The geometry panel of a machine: the operating area, margins and origin editor instead of
    /// the derived parameters (a robot keeps them: joint space)
    geometry_editor: bool,
}

fn same_value(a: &str, b: &str) -> bool {
    match (parse_number(a), parse_number(b)) {
        (Some(x), Some(y)) => x == y,
        _ => a.trim() == b.trim(),
    }
}

/// The panels of this build: the parameters compiled in it (the advanced ones only on request)
fn build_panels(studio: Studio) -> Vec<PanelView> {
    let advanced = studio.advanced.get();
    let footprint = studio.footprint.get();
    studio
        .with_resolved(|r| {
            let infos: BTreeMap<String, Info> = r
                .params()
                .into_iter()
                .filter(|p| advanced || !p.advanced)
                .filter_map(|p| {
                    let mut default = r.default_value(p)?;
                    // The Z probe point (X, Y): without a value, the center of the travel
                    if p.name == studio_core::geometry::Z_PROBE_POINT
                        && let ParamValue::Vector(values) = &mut default
                        && values.is_empty()
                    {
                        *values = r.z_probe_point_default();
                    }
                    // A vector without defaults: one input per axis of the build
                    if let ParamValue::Vector(values) = &mut default
                        && values.is_empty()
                    {
                        *values = r.axes().iter().map(|a| (a.to_string(), String::new())).collect();
                    }
                    let (ty, vector) = match &p.kind {
                        ParamKind::Scalar { ty } => (ty.clone(), false),
                        ParamKind::Vector { ty } => (ty.clone(), true),
                    };
                    let docs = p.active_definitions(r.board, &r.features).first().map(|d| d.docs.clone()).unwrap_or_default();
                    Some((
                        p.name.clone(),
                        Info {
                            name: p.name.clone(),
                            label: studio_core::i18n::tr(&p.label),
                            unit: p.unit.clone(),
                            ty,
                            default,
                            help: p.help.as_deref().map(studio_core::i18n::tr),
                            docs,
                            runtime: runtime_code(&p.name),
                            from_config: p.config_default.is_some() && !vector,
                            slope: if p.footprint {
                                footprint.as_ref().and_then(|fp| fp.param_slope(r.catalog, &r.profile.id, &p.name))
                            } else {
                                None
                            },
                        },
                    ))
                })
                .collect();
            let build_axes = r.axes();
            PANELS
                .iter()
                .filter_map(|panel| {
                    let mut rows = Vec::new();
                    let mut scalars = Vec::new();
                    if panel.id == layout::OTHER {
                        for (name, info) in &infos {
                            if layout::panel_of(name).id == layout::OTHER {
                                match info.default {
                                    ParamValue::Vector(_) => rows.push(RowView::Vector(info.clone())),
                                    ParamValue::Scalar(_) => scalars.push(info.clone()),
                                }
                            }
                        }
                    } else {
                        for row in panel.rows {
                            match row {
                                Row::Vector(name) => {
                                    if let Some(info) = infos.get(*name) {
                                        rows.push(RowView::Vector(info.clone()));
                                    }
                                }
                                Row::Cells { label, cells, choices, notes } => {
                                    let cells: Vec<(String, Info)> = cells
                                        .iter()
                                        .filter_map(|(col, name)| infos.get(*name).map(|i| (col.to_string(), i.clone())))
                                        .collect();
                                    if !cells.is_empty() {
                                        rows.push(RowView::Cells {
                                            label,
                                            cells,
                                            choices: *choices,
                                            notes: notes
                                                .iter()
                                                .filter(|(col, _)| build_axes.contains(col))
                                                .map(|(c, t)| (c.to_string(), t.to_string()))
                                                .collect(),
                                        });
                                    }
                                }
                                Row::Derived(d) => {
                                    let needs: &[&str] = match d {
                                        Derived::StepsPerMm | Derived::MmPerStep => &["DEFAULT_UNITS_PER_WU", "DEFAULT_MICRO_STEPS_PER_AXIS"],
                                        Derived::StepRateSpeed => &[
                                            "DEFAULT_UNITS_PER_WU",
                                            "DEFAULT_MICRO_STEPS_PER_AXIS",
                                            "STEP_PLANNER_CLOCK_FREQUENCY",
                                        ],
                                    };
                                    if needs.iter().all(|n| r.catalog.param(n).is_some_and(|p| r.default_value(p).is_some())) {
                                        rows.push(RowView::Derived(*d));
                                    }
                                }
                            }
                        }
                        scalars = panel.scalars.iter().filter_map(|n| infos.get(*n).cloned()).collect();
                    }
                    if rows.iter().all(|r| matches!(r, RowView::Derived(_))) && scalars.is_empty() {
                        return None;
                    }
                    let columns: Vec<(String, String)> = match panel.columns {
                        Columns::Axes => {
                            let mut keys = BTreeSet::new();
                            for row in &rows {
                                match row {
                                    RowView::Vector(info) => {
                                        if let ParamValue::Vector(values) = &info.default {
                                            keys.extend(values.keys().cloned());
                                        }
                                    }
                                    RowView::Cells { cells, notes, .. } => {
                                        keys.extend(cells.iter().map(|(c, _)| c.clone()));
                                        keys.extend(notes.iter().map(|(c, _)| c.clone()));
                                    }
                                    RowView::Derived(_) => {}
                                }
                            }
                            let mut keys: Vec<String> = keys.into_iter().collect();
                            keys.sort_by_key(|k| layout::axis_order(k));
                            keys.into_iter().map(|k| (k.clone(), k.to_uppercase())).collect()
                        }
                        Columns::Fixed(cols) => cols
                            .iter()
                            .filter(|(key, _)| {
                                rows.iter().any(|r| matches!(r, RowView::Cells { cells, .. } if cells.iter().any(|(c, _)| c == key)))
                            })
                            .map(|(k, t)| (k.to_string(), studio_core::i18n::tr(t)))
                            .collect(),
                    };
                    let mut names: Vec<String> = Vec::new();
                    for row in &rows {
                        match row {
                            RowView::Vector(info) => names.push(info.name.clone()),
                            RowView::Cells { cells, .. } => names.extend(cells.iter().map(|(_, i)| i.name.clone())),
                            RowView::Derived(_) => {}
                        }
                    }
                    names.extend(scalars.iter().map(|i| i.name.clone()));
                    let geometry_editor = panel.id == "geometry"
                        && r.has_geometry()
                        && r.kinematics() != studio_core::machine::Kinematics::Anthropomorphic;
                    Some(PanelView { panel, columns, rows, scalars, names, geometry_editor })
                })
                .collect::<Vec<_>>()
        })
        .unwrap_or_default()
}

#[component]
pub fn ParamsPage() -> impl IntoView {
    let studio = use_studio();
    // The structure depends on the board, the profile, the features and the advanced switch, not on
    // the values
    let key = Memo::new(move |_| {
        studio.spec.with(|s| {
            s.as_ref().map(|s| {
                // The travel too: the default of the Z probe point is its center
                let travel = [studio_core::geometry::WORLD_SIZE, studio_core::geometry::HOMING_POINT].map(|n| format!("{:?}", s.overrides.get(n)));
                (s.board.clone(), s.profile.clone(), s.extra_features.clone(), s.removed_features.clone(), travel)
            })
        })
    });
    let panels = Memo::new(move |_| {
        key.track();
        studio.advanced.track();
        studio.catalog.track();
        studio.footprint.track();
        untrack(|| build_panels(studio))
    });
    let entries = Signal::derive(move || {
        let overrides: BTreeSet<String> = studio.spec.with(|s| s.as_ref().map(|s| s.overrides.keys().cloned().collect()).unwrap_or_default());
        panels
            .get()
            .iter()
            .map(|p| {
                let changed = p.names.iter().filter(|n| overrides.contains(*n)).count();
                IndexEntry::new(p.panel.id.to_string(), studio_core::i18n::tr(p.panel.title), (changed > 0).then(|| changed.to_string()))
            })
            .collect()
    });
    let changed = move || studio.spec.with(|s| s.as_ref().map(|s| s.overrides.len()).unwrap_or(0));

    view! {
        <PageHead title=Step::Parameters.label()>
            <button
                class="btn"
                prop:disabled=move || changed() == 0
                title=move || (changed() == 0).then(|| t!("Nothing to reset: every parameter has its default."))
                on:click=move |_| {
                    studio
                        .update_spec(|s| {
                            s.overrides.clear();
                            s.geometry = None;
                        })
                }
            >
                {move || t!("Reset all ({n})", n = changed())}
            </button>
            <NextButton from=Step::Parameters />
        </PageHead>
        <div class="with-index">
            <SectionIndex step=Step::Parameters entries=entries />
            <div class="sections">
                <p class="muted intro">
                    {t!("Values compiled into the firmware (build-time overrides). Those with a G-code badge can also be changed \
                     on a running board and saved with M500. Hover a row to see it in the schematic.")}
                </p>
                <FootprintMeters compact=true />
                {move || {
                    let warnings: Vec<_> = studio
                        .footprint_issues()
                        .into_iter()
                        .filter(|i| i.severity == studio_core::validate::Severity::Warning)
                        .collect();
                    (!warnings.is_empty()).then(|| view! { <Issues issues=warnings /> })
                }}
                <For each=move || panels.get() key=|p| format!("{p:?}") let:panel>
                    <PanelSection view=panel />
                </For>
            </div>
        </div>
    }
}

#[component]
fn PanelSection(view: PanelView) -> impl IntoView {
    let studio = use_studio();
    let names = view.names.clone();
    let changed = {
        let names = names.clone();
        move || studio.spec.with(|s| s.as_ref().map(|s| names.iter().filter(|n| s.overrides.contains_key(*n)).count()).unwrap_or(0))
    };
    let reset = {
        let names = names.clone();
        let geometry = view.panel.id == "geometry";
        move |_| {
            studio.update_spec(|s| {
                for n in &names {
                    s.overrides.remove(n);
                }
                if geometry {
                    s.geometry = None;
                }
            })
        }
    };
    let matrix = if view.geometry_editor {
        Some(view! { <crate::pages::geometry::GeometryEditor /> }.into_any())
    } else {
        (!view.rows.is_empty()).then(|| matrix(&view).into_any())
    };
    let scalars = (!view.scalars.is_empty()).then(|| {
        view! { <div class="scalars">{view.scalars.iter().cloned().map(|info| view! { <ScalarRow info=info /> }).collect_view()}</div> }
    });
    let changed_label = changed.clone();
    view! {
        <section class="panel" id=format!("section-{}", view.panel.id) data-spy>
            <header class="panel-head">
                <h2>{studio_core::i18n::tr(view.panel.title)}</h2>
                <div class="panel-actions">
                    <Show when=move || { changed_label() > 0 }>
                        <span class="badge badge-accent">{let changed = changed.clone(); move || t!("{n} changed", n = changed())}</span>
                        <button class="btn btn-small" on:click=reset.clone()>
                            {t!("Reset panel")}
                        </button>
                    </Show>
                </div>
            </header>
            <div class="panel-body">
                <p class="muted small intro">{studio_core::i18n::tr(view.panel.intro)}</p>
                <PanelIssues names=names />
                {matrix}
                {scalars}
            </div>
        </section>
    }
}

/// The checks about the parameters of a panel (they follow the values)
#[component]
fn PanelIssues(names: Vec<String>) -> impl IntoView {
    let studio = use_studio();
    move || {
        let catalog = studio.catalog.get()?;
        let spec = studio.spec.get()?;
        let found: Vec<_> = validate::validate(&catalog, &spec)
            .into_iter()
            .chain(studio.footprint_issues())
            .filter(|i| i.param.as_ref().is_some_and(|p| names.contains(p)))
            .collect();
        (!found.is_empty()).then(|| view! { <Issues issues=found show_info=true /> })
    }
}

fn matrix(view: &PanelView) -> impl IntoView + use<> {
    let n = view.columns.len();
    let template = format!("--mx-n: {n}");
    let header = view
        .columns
        .iter()
        .map(|(key, title)| view! { <div class=format!("mx-col col-{key}")>{title.clone()}</div> })
        .collect_view();
    let rows = view
        .rows
        .iter()
        .cloned()
        .map(|row| {
            let columns = view.columns.clone();
            match row {
                RowView::Vector(info) => view! { <VectorRow info=info columns=columns /> }.into_any(),
                RowView::Cells { label, cells, choices, notes } => {
                    view! { <CellsRow label=label cells=cells choices=choices notes=notes columns=columns /> }.into_any()
                }
                RowView::Derived(d) => view! { <DerivedRow derived=d columns=columns /> }.into_any(),
            }
        })
        .collect_view();
    view! {
        <div class="matrix-wrap">
            <div class="matrix" style=template>
                <div class="mx-row mx-header">
                    <div class="mx-label"></div>
                    {header}
                    <div></div>
                </div>
                {rows}
            </div>
        </div>
    }
}

/// The label block of a parameter: name, unit, runtime G-code, `[env]` badge, variable
fn label_block(info: &Info, open: RwSignal<bool>) -> impl IntoView + use<> {
    let unit = info.unit.clone().map(|u| view! { <span class="unit-chip">{u}</span> });
    let runtime = info.runtime.map(|code| view! { <span class="badge badge-gcode" title=t!("Also settable at runtime")>{code}</span> });
    let config = info.from_config.then(|| {
        view! { <span class="badge" title=t!("Default set by the [env] of the checkout's .cargo/config.toml")>"config"</span> }
    });
    let has_help = info.help_text().is_some() || !info.docs.is_empty();
    let slope = info.slope.map(slope_chip);
    view! {
        <div class="p-label">
            <span class="p-title">
                <span class="p-name">{info.label.clone()}</span>
                {unit}
                {runtime}
                {config}
                {slope}
                {has_help
                    .then(|| {
                        view! {
                            <button
                                class="info-btn"
                                title=t!("Explain")
                                aria-expanded=move || open.get().to_string()
                                on:click=move |_| open.update(|o| *o = !*o)
                            >
                                "i"
                            </button>
                        }
                    })}
            </span>
            <code class="p-env">{info.name.clone()}</code>
        </div>
    }
}

/// The help of a parameter, under its row when opened
fn help_block(info: &Info, open: RwSignal<bool>) -> impl IntoView + use<> {
    let help = info.help_text();
    let docs = info.docs.clone();
    move || {
        open.get().then(|| {
            view! {
                <div class="p-help">
                    {help.clone().map(|h| view! { <p>{h}</p> })}
                    {(!docs.is_empty())
                        .then(|| {
                            view! {
                                <details>
                                    <summary class="small">{t!("Notes from the source (English)")}</summary>
                                    <p class="docs small">{docs.clone()}</p>
                                </details>
                            }
                        })}
                </div>
            }
        })
    }
}

fn overridden(studio: Studio, name: String) -> impl Fn() -> bool + Clone + Send + Sync + 'static {
    move || studio.spec.with(|s| s.as_ref().is_some_and(|s| s.overrides.contains_key(&name)))
}

fn hot_handlers(studio: Studio, name: String) -> (impl Fn() + Clone + 'static, impl Fn() + Clone + 'static) {
    let enter = {
        let name = name.clone();
        move || studio.hot.set(Some(name.clone()))
    };
    let leave = move || {
        if studio.hot.with_untracked(|h| h.as_deref() == Some(name.as_str())) {
            studio.hot.set(None);
        }
    };
    (enter, leave)
}

#[component]
fn VectorRow(info: Info, columns: Vec<(String, String)>) -> impl IntoView {
    let studio = use_studio();
    let open = RwSignal::new(false);
    let is_changed = overridden(studio, info.name.clone());
    let (enter, leave) = hot_handlers(studio, info.name.clone());
    let reset = {
        let name = info.name.clone();
        move |_| {
            studio.update_spec(|s| {
                s.overrides.remove(&name);
            })
        }
    };
    let cells = columns
        .iter()
        .map(|(axis, _)| match info.default_axis(axis) {
            Some(default) => axis_input(studio, &info, axis, default).into_any(),
            None => view! { <div class="mx-cell mx-empty">"\u{2014}"</div> }.into_any(),
        })
        .collect_view();
    let label = label_block(&info, open);
    let help = help_block(&info, open);
    view! {
        <div
            class="mx-row"
            class:changed=is_changed.clone()
            id=format!("param-{}", info.name)
            on:mouseenter={ let enter = enter.clone(); move |_| enter() }
            on:focusin=move |_| enter()
            on:mouseleave={ let leave = leave.clone(); move |_| leave() }
            on:focusout=move |_| leave()
        >
            <div class="mx-label">{label}</div>
            {cells}
            <div class="mx-reset">
                <Show when=is_changed.clone()>
                    <button class="reset-btn" title=t!("Back to the default") on:click=reset.clone()>
                        "\u{21ba}"
                    </button>
                </Show>
            </div>
        </div>
        {help}
    }
}

fn axis_input(studio: Studio, info: &Info, axis: &str, default: String) -> impl IntoView + use<> {
    let name = info.name.clone();
    let ty = info.ty.clone();
    let axis = axis.to_string();
    let current = {
        let (name, axis) = (name.clone(), axis.clone());
        move || {
            studio.spec.with(|s| match s.as_ref().and_then(|s| s.overrides.get(&name)) {
                Some(ParamValue::Vector(values)) => values.get(&axis).cloned(),
                _ => None,
            })
        }
    };
    let invalid = {
        let (current, ty, var) = (current.clone(), ty.clone(), format!("{}_{}", name, axis.to_uppercase()));
        move || current().is_some_and(|v| check_value(&ty, &var, &v).is_err())
    };
    let set = {
        let (name, axis, default) = (name.clone(), axis.clone(), default.clone());
        move |value: String| {
            let value = value.trim().to_string();
            studio.update_spec(|s| {
                let mut values = match s.overrides.remove(&name) {
                    Some(ParamValue::Vector(values)) => values,
                    _ => BTreeMap::new(),
                };
                if value.is_empty() || same_value(&value, &default) {
                    values.remove(&axis);
                } else {
                    values.insert(axis.clone(), value);
                }
                if !values.is_empty() {
                    s.overrides.insert(name.clone(), ParamValue::Vector(values));
                }
            });
        }
    };
    let shown = default.clone();
    let changed = {
        let current = current.clone();
        move || current().is_some()
    };
    let title = t!("{name}_{axis} (default {default})", name = name, axis = axis.to_uppercase(), default = if default.is_empty() { t!("none") } else { default.clone() });
    view! {
        <div class=format!("mx-cell col-{axis}") class:changed=changed class:invalid=invalid>
            <input
                id=format!("param-{name}-{axis}")
                type="text"
                inputmode="decimal"
                aria-label=title.clone()
                title=title
                placeholder=default.clone()
                prop:value=move || current().unwrap_or_else(|| shown.clone())
                on:change=move |ev| set(event_target_value(&ev))
            />
        </div>
    }
}

/// The current override of a scalar, if any
fn scalar_current(studio: Studio, name: String) -> impl Fn() -> Option<String> + Clone + Send + Sync + 'static {
    move || {
        studio.spec.with(|s| match s.as_ref().and_then(|s| s.overrides.get(&name)) {
            Some(ParamValue::Scalar(v)) => Some(v.clone()),
            _ => None,
        })
    }
}

fn scalar_setter(studio: Studio, name: String, default: String) -> impl Fn(String) + Clone + 'static {
    move |value: String| {
        let value = value.trim().to_string();
        studio.update_spec(|s| {
            if value.is_empty() || same_value(&value, &default) {
                s.overrides.remove(&name);
            } else {
                s.overrides.insert(name.clone(), ParamValue::Scalar(value));
            }
        });
    }
}

/// The input of a scalar: a text field, a switch (booleans) or a two-way choice
/// The input of a parameter; `label`: its accessible name, the visible label of its row (and the
/// axis of a cell)
fn scalar_input(studio: Studio, info: &Info, id: String, label: String, choices: Option<(&'static str, &'static str)>) -> AnyView {
    let default = info.default_scalar();
    let current = scalar_current(studio, info.name.clone());
    let set = scalar_setter(studio, info.name.clone(), default.clone());
    // One of a few values (the port of the M117/M118 messages): the ones whose feature is off are
    // shown, disabled, with the feature they need
    if let Some(choices) = studio_core::layout::param_choices(&info.name) {
        let options = move || {
            let enabled = |f: &str| studio.with_resolved(|r| r.has_feature(f)).unwrap_or(false);
            let current = current().unwrap_or_else(|| default.clone());
            choices
                .iter()
                .map(|c| {
                    let available = c.feature.is_none_or(&enabled);
                    let mut text = studio_core::i18n::tr(c.label);
                    if c.value == default {
                        text = t!("{choice} (default)", choice = text);
                    }
                    if let (false, Some(f)) = (available, c.feature) {
                        text = t!("{choice} \u{2014} needs {feature}", choice = text, feature = f);
                    }
                    view! { <option value=c.value selected=c.value == current disabled=!available>{text}</option> }
                })
                .collect_view()
        };
        return view! {
            <select id=id class="value value-choice" aria-label=label title=info.name.clone() on:change=move |ev| set(event_target_value(&ev))>
                {options}
            </select>
        }
        .into_any();
    }
    if info.ty == "bool" {
        let default_on = default == "true";
        let value = {
            let current = current.clone();
            move || current().map(|v| v == "true").unwrap_or(default_on)
        };
        return match choices {
            Some((off, on)) => {
                let (set_off, set_on) = (set.clone(), set);
                let (v1, v1b, v2, v2b) = (value.clone(), value.clone(), value.clone(), value);
                view! {
                    <div class="segmented" role="group" id=id aria-label=label title=info.name.clone()>
                        <button class:active=move || !v1() aria-pressed=move || (!v1b()).to_string() on:click=move |_| set_off("false".into())>
                            {studio_core::i18n::tr(off)}
                        </button>
                        <button class:active=move || v2() aria-pressed=move || v2b().to_string() on:click=move |_| set_on("true".into())>
                            {studio_core::i18n::tr(on)}
                        </button>
                    </div>
                }
                .into_any()
            }
            None => view! {
                <label class="switch-label" title=info.name.clone()>
                    <input
                        id=id
                        type="checkbox"
                        class="switch"
                        aria-label=label
                        prop:checked=value
                        on:change=move |ev| set(event_target_checked(&ev).to_string())
                    />
                    <span class="muted small">{if default_on { t!("default on") } else { t!("default off") }}</span>
                </label>
            }
            .into_any(),
        };
    }
    let numeric = !info.ty.contains("str");
    let shown = default.clone();
    let invalid = {
        let (current, ty, name) = (current.clone(), info.ty.clone(), info.name.clone());
        move || current().is_some_and(|v| check_value(&ty, &name, &v).is_err())
    };
    view! {
        <input
            id=id
            class="value"
            aria-label=label
            class:invalid=invalid
            type="text"
            inputmode=if numeric { "decimal" } else { "text" }
            title=t!("{name} (default {default})", name = info.name, default = default)
            placeholder=default.clone()
            prop:value=move || current().unwrap_or_else(|| shown.clone())
            on:change=move |ev| set(event_target_value(&ev))
        />
    }
    .into_any()
}

#[component]
fn CellsRow(
    label: &'static str,
    cells: Vec<(String, Info)>,
    choices: Option<(&'static str, &'static str)>,
    notes: Vec<(String, String)>,
    columns: Vec<(String, String)>,
) -> impl IntoView {
    let studio = use_studio();
    let names: Vec<String> = cells.iter().map(|(_, i)| i.name.clone()).collect();
    let is_changed = {
        let names = names.clone();
        move || studio.spec.with(|s| s.as_ref().is_some_and(|s| names.iter().any(|n| s.overrides.contains_key(n))))
    };
    let reset = {
        let names = names.clone();
        move |_| {
            studio.update_spec(|s| {
                for n in &names {
                    s.overrides.remove(n);
                }
            })
        }
    };
    let open = RwSignal::new(false);
    let unit = cells.first().and_then(|(_, i)| i.unit.clone());
    let help: Vec<(String, String)> =
        cells.iter().filter_map(|(c, i)| i.help_text().map(|h| (c.to_uppercase(), h))).collect();
    let row_cells = columns
        .iter()
        .map(|(col, _)| {
            if let Some((_, info)) = cells.iter().find(|(c, _)| c == col) {
                let (enter, leave) = hot_handlers(studio, info.name.clone());
                let changed = overridden(studio, info.name.clone());
                let input = scalar_input(studio, info, format!("param-{}", info.name), format!("{} {}", studio_core::i18n::tr(label), col.to_uppercase()), choices);
                view! {
                    <div
                        class=format!("mx-cell col-{col}")
                        class:changed=changed
                        on:mouseenter={ let enter = enter.clone(); move |_| enter() }
                        on:focusin=move |_| enter()
                        on:mouseleave={ let leave = leave.clone(); move |_| leave() }
                        on:focusout=move |_| leave()
                    >
                        {input}
                    </div>
                }
                .into_any()
            } else if let Some((_, note)) = notes.iter().find(|(c, _)| c == col) {
                view! { <div class="mx-cell mx-note">{note.clone()}</div> }.into_any()
            } else {
                view! { <div class="mx-cell mx-empty">"\u{2014}"</div> }.into_any()
            }
        })
        .collect_view();
    let envs = names.join(", ");
    view! {
        <div class="mx-row" class:changed=is_changed.clone()>
            <div class="mx-label">
                <div class="p-label">
                    <span class="p-title">
                        <span class="p-name">{studio_core::i18n::tr(label)}</span>
                        {unit.map(|u| view! { <span class="unit-chip">{u}</span> })}
                        {(!help.is_empty())
                            .then(|| {
                                view! {
                                    <button
                                        class="info-btn"
                                        title=t!("Explain")
                                        aria-expanded=move || open.get().to_string()
                                        on:click=move |_| open.update(|o| *o = !*o)
                                    >
                                        "i"
                                    </button>
                                }
                            })}
                    </span>
                    <code class="p-env">{envs}</code>
                </div>
            </div>
            {row_cells}
            <div class="mx-reset">
                <Show when=is_changed.clone()>
                    <button class="reset-btn" title=t!("Back to the defaults") on:click=reset.clone()>
                        "\u{21ba}"
                    </button>
                </Show>
            </div>
        </div>
        {move || {
            open.get()
                .then(|| {
                    view! {
                        <div class="p-help">
                            {help
                                .iter()
                                .map(|(c, h)| view! { <p><strong>{c.clone()}</strong> " " {h.clone()}</p> })
                                .collect_view()}
                        </div>
                    }
                })
        }}
    }
}

#[component]
fn DerivedRow(derived: Derived, columns: Vec<(String, String)>) -> impl IntoView {
    let studio = use_studio();
    let values = move || {
        studio
            .with_resolved(|r| {
                let units = r.vector("DEFAULT_UNITS_PER_WU");
                let micro = r.vector("DEFAULT_MICRO_STEPS_PER_AXIS");
                let speed = r.vector("DEFAULT_MAX_SPEED_PS");
                let clock = r.scalar("STEP_PLANNER_CLOCK_FREQUENCY");
                let mut out: BTreeMap<String, (f64, bool)> = BTreeMap::new();
                for (axis, u) in &units {
                    let Some(m) = micro.get(axis) else { continue };
                    let steps = u * m;
                    match derived {
                        Derived::StepsPerMm => {
                            out.insert(axis.clone(), (steps, false));
                        }
                        Derived::MmPerStep => {
                            if steps > 0.0 {
                                out.insert(axis.clone(), (1.0 / steps, false));
                            }
                        }
                        Derived::StepRateSpeed => {
                            if let (Some(clock), true) = (clock, steps > 0.0) {
                                let top = clock / steps;
                                let over = speed.get(axis).is_some_and(|s| *s > top);
                                out.insert(axis.clone(), (top, over));
                            }
                        }
                    }
                }
                out
            })
            .unwrap_or_default()
    };
    let cells = columns
        .iter()
        .map(|(axis, _)| {
            let axis = axis.clone();
            move || match values().get(&axis) {
                Some((v, over)) => {
                    let text = derived.format(*v);
                    view! {
                        <div class="mx-cell mx-derived" class:over=*over title=if *over { t!("The max speed above exceeds this") } else { String::new() }>
                            {text}
                        </div>
                    }
                    .into_any()
                }
                None => view! { <div class="mx-cell mx-empty">"\u{2014}"</div> }.into_any(),
            }
        })
        .collect_view();
    view! {
        <div class="mx-row mx-derived-row">
            <div class="mx-label">
                <div class="p-label">
                    <span class="p-title">
                        <span class="p-name">{derived.label()}</span>
                        <span class="unit-chip">{derived.unit()}</span>
                        <span class="badge">"derived"</span>
                    </span>
                </div>
            </div>
            {cells}
            <div></div>
        </div>
    }
}

#[component]
fn ScalarRow(info: Info) -> impl IntoView {
    let studio = use_studio();
    let open = RwSignal::new(false);
    let is_changed = overridden(studio, info.name.clone());
    let (enter, leave) = hot_handlers(studio, info.name.clone());
    let reset = {
        let name = info.name.clone();
        move |_| {
            studio.update_spec(|s| {
                s.overrides.remove(&name);
            })
        }
    };
    let input = scalar_input(studio, &info, format!("param-{}-input", info.name), info.label.clone(), None);
    let short_help = info.help_text().map(|h| {
        let h = if h.len() > 160 { format!("{}\u{2026}", h.chars().take(157).collect::<String>()) } else { h };
        view! { <p class="muted small p-short">{h}</p> }
    });
    let label = label_block(&Info { unit: None, ..info.clone() }, open);
    let help = help_block(&info, open);
    let unit = info.unit.clone().unwrap_or_default();
    view! {
        <div
            class="srow"
            class:changed=is_changed.clone()
            id=format!("param-{}", info.name)
            on:mouseenter={ let enter = enter.clone(); move |_| enter() }
            on:focusin=move |_| enter()
            on:mouseleave={ let leave = leave.clone(); move |_| leave() }
            on:focusout=move |_| leave()
        >
            <div class="srow-label">
                {label}
                {short_help}
            </div>
            <div class="srow-input">{input}</div>
            <div class="srow-unit muted small">{unit}</div>
            <div class="mx-reset">
                <Show when=is_changed.clone()>
                    <button class="reset-btn" title=t!("Back to the default") on:click=reset.clone()>
                        "\u{21ba}"
                    </button>
                </Show>
            </div>
        </div>
        {help}
    }
}
