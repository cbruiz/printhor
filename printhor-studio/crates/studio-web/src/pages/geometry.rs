//! The editor of the machine geometry (the "Machine geometry" panel of the parameters): the
//! printable area, the margins the axes travel beyond it and the G-code origin in it. The world
//! size, homing point and center of the firmware are derived from them (see
//! `studio_core::geometry`) and shown read-only below.

use leptos::prelude::*;
use studio_core::geometry::{self, GeometryLayout};
use studio_core::spec::parse_number;

use crate::app::{Studio, use_studio};

const XYZ: [&str; 3] = ["x", "y", "z"];

/// An editable row: which field of the layout, its input name and texts
#[derive(Clone, Copy, PartialEq)]
enum Field {
    Printable,
    MarginMin,
    MarginMax,
    Origin,
}

impl Field {
    fn input(&self) -> &'static str {
        match self {
            Field::Printable => geometry::PRINTABLE,
            Field::MarginMin => geometry::MARGIN_MIN,
            Field::MarginMax => geometry::MARGIN_MAX,
            Field::Origin => geometry::ORIGIN,
        }
    }

    fn label(&self) -> String {
        match self {
            Field::Printable => t!("Printable area"),
            Field::MarginMin => t!("Margin before the area"),
            Field::MarginMax => t!("Margin after the area"),
            Field::Origin => t!("G-code origin (X0 Y0 Z0)"),
        }
    }

    fn help(&self) -> String {
        match self {
            Field::Printable => t!("What the tool can work on: the bed of a printer (typically 220 × 220 × 220 mm), the table of a CNC, the area of a laser. Drawn as the solid frame of the schematic."),
            Field::MarginMin => t!("How far the axis travels before the printable area, up to the end-stop at the minimum: to the left (X), to the front (Y), below (Z). Drawn as an arrow from the area to the end of the travel."),
            Field::MarginMax => t!("How far the axis travels after the printable area: to the right (X), to the back (Y), above (Z). Drawn as an arrow from the area to the end of the travel."),
            Field::Origin => t!("Where X0 Y0 Z0 of the G-code is, from the minimum corner of the printable area (left, front, bottom). 0, 0, 0: that corner, as the slicers expect; the center of the bed for a CNC working from the center."),
        }
    }

    /// The side of each axis the field is on
    fn sides(&self) -> [Option<String>; 3] {
        match self {
            Field::MarginMin => [Some(t!("left")), Some(t!("front")), Some(t!("bottom"))],
            Field::MarginMax => [Some(t!("right")), Some(t!("back")), Some(t!("top"))],
            _ => [None, None, None],
        }
    }

    fn get(&self, l: &GeometryLayout) -> [f64; 3] {
        match self {
            Field::Printable => l.printable,
            Field::MarginMin => l.margin_min,
            Field::MarginMax => l.margin_max,
            Field::Origin => l.origin,
        }
    }

    fn set(&self, l: &mut GeometryLayout, axis: usize, v: f64) {
        match self {
            Field::Printable => l.printable[axis] = v,
            Field::MarginMin => l.margin_min[axis] = v,
            Field::MarginMax => l.margin_max[axis] = v,
            Field::Origin => l.origin[axis] = v,
        }
    }
}

fn fmt(v: f64) -> String {
    let text = format!("{v:.3}");
    let text = text.trim_end_matches('0').trim_end_matches('.');
    if text == "-0" { "0".into() } else { text.into() }
}

/// (the layout, the one of the board defaults, the axes of the build)
fn layouts(studio: Studio) -> Option<(GeometryLayout, GeometryLayout, [bool; 3])> {
    studio.with_resolved(|r| (r.geometry_layout(), r.default_geometry_layout(), r.xyz()))
}

/// Applies a value: the layout with it, if valid (else the problems)
fn apply(studio: Studio, field: Field, axis: usize, text: &str) -> Result<(), String> {
    let value = parse_number(text.trim()).ok_or_else(|| t!("Not a number"))?;
    let (Some(catalog), Some(spec)) = (studio.catalog.get_untracked(), studio.spec.get_untracked()) else { return Ok(()) };
    let updated = {
        let r = spec.resolve(&catalog).map_err(|e| e.to_string())?;
        let mut layout = r.geometry_layout();
        field.set(&mut layout, axis, value);
        let problems = layout.problems(r.xyz());
        if !problems.is_empty() {
            return Err(problems.join(". "));
        }
        let mut updated = spec.clone();
        updated.set_geometry(&r, layout);
        updated
    };
    studio.spec.set(Some(updated));
    Ok(())
}

#[component]
pub fn GeometryEditor() -> impl IntoView {
    let studio = use_studio();
    let axes = Memo::new(move |_| layouts(studio).map(|(_, _, a)| a).unwrap_or([true; 3]));
    let columns: Vec<usize> = (0..3).filter(|i| axes.get_untracked()[*i]).collect();
    let n = columns.len();
    let header = columns
        .iter()
        .map(|i| view! { <div class=format!("mx-col col-{}", XYZ[*i])>{XYZ[*i].to_uppercase()}</div> })
        .collect_view();
    let rows = [Field::Printable, Field::MarginMin, Field::MarginMax, Field::Origin]
        .into_iter()
        .map(|field| view! { <FieldRow field=field columns=columns.clone() /> })
        .collect_view();
    let derived = [
        (geometry::WORLD_SIZE, t!("World size (travel)"), 0usize),
        (geometry::HOMING_POINT, t!("Homing point (travel minimum)"), 1),
        (geometry::WORLD_CENTER, t!("World center"), 2),
    ]
    .into_iter()
    .map(|(name, label, which)| view! { <DerivedGeometryRow name=name label=label which=which columns=columns.clone() /> })
    .collect_view();
    view! {
        <div class="geometry-enu">
            <strong>{t!("Coordinates: ENU")}</strong>
            " "
            {t!("(East, North, Up; right-handed), seen from the front of the machine: X+ to the right (east), Y+ away from you to the back (north), Z+ up. So the margins before the area are on the left (X), at the front (Y) and below (Z), the ones after it on the right, at the back and above. The end-stops are where the travel ends: at its minimum (left, front, bottom) unless X or Y homes towards the maximum (End-stops and homing).")}
        </div>
        <div class="matrix-wrap">
            <div class="matrix" style=format!("--mx-n: {n}")>
                <div class="mx-row mx-header">
                    <div class="mx-label"></div>
                    {header}
                    <div></div>
                </div>
                {rows}
                {derived}
            </div>
        </div>
    }
}

#[component]
fn FieldRow(field: Field, columns: Vec<usize>) -> impl IntoView {
    let studio = use_studio();
    let open = RwSignal::new(false);
    let error = RwSignal::new(None::<String>);
    let name = field.input();
    let current = move || layouts(studio);
    let changed = move || current().is_some_and(|(l, d, a)| (0..3).any(|i| a[i] && (field.get(&l)[i] - field.get(&d)[i]).abs() > 1e-9));
    let enter = move || studio.hot.set(Some(name.to_string()));
    let leave = move || {
        if studio.hot.with_untracked(|h| h.as_deref() == Some(name)) {
            studio.hot.set(None);
        }
    };
    let sides = field.sides();
    let cells = columns
        .iter()
        .map(|&i| {
            let value = move || current().map(|(l, _, _)| fmt(field.get(&l)[i])).unwrap_or_default();
            let default = move || current().map(|(_, d, _)| fmt(field.get(&d)[i])).unwrap_or_default();
            let cell_changed = move || current().is_some_and(|(l, d, _)| (field.get(&l)[i] - field.get(&d)[i]).abs() > 1e-9);
            let side = sides[i].clone();
            let title = move || t!("{axis}: default {default} mm", axis = XYZ[i].to_uppercase(), default = default());
            view! {
                <div class=format!("mx-cell col-{}", XYZ[i]) class:changed=cell_changed class:invalid=move || error.get().is_some()>
                    <input
                        id=format!("param-{name}-{}", XYZ[i])
                        type="text"
                        inputmode="decimal"
                        aria-label=format!("{} {}", field.label(), XYZ[i].to_uppercase())
                        title=title
                        prop:value=value
                        on:change=move |ev| {
                            let text = event_target_value(&ev);
                            match apply(studio, field, i, &text) {
                                Ok(()) => error.set(None),
                                Err(e) => error.set(Some(e)),
                            }
                        }
                    />
                    {side.map(|s| view! { <span class="mx-side">{s}</span> })}
                </div>
            }
        })
        .collect_view();
    view! {
        <div
            class="mx-row"
            class:changed=changed
            id=format!("param-{name}")
            on:mouseenter=move |_| enter()
            on:focusin=move |_| enter()
            on:mouseleave=move |_| leave()
            on:focusout=move |_| leave()
        >
            <div class="mx-label">
                <div class="p-label">
                    <span class="p-title">
                        <span class="p-name">{field.label()}</span>
                        <span class="unit-chip">"mm"</span>
                        <button
                            class="info-btn"
                            title=t!("Explain")
                            aria-expanded=move || open.get().to_string()
                            on:click=move |_| open.update(|o| *o = !*o)
                        >
                            "i"
                        </button>
                    </span>
                </div>
            </div>
            {cells}
            <div></div>
        </div>
        {move || error.get().map(|e| view! { <div class="p-help p-error">{e}</div> })}
        {move || open.get().then(|| view! { <div class="p-help"><p>{field.help()}</p></div> })}
    }
}

/// A derived firmware parameter, read-only
#[component]
fn DerivedGeometryRow(name: &'static str, label: String, which: usize, columns: Vec<usize>) -> impl IntoView {
    let studio = use_studio();
    let values = move || {
        layouts(studio).map(|(l, _, _)| match which {
            0 => l.world_size(),
            1 => l.homing_point(),
            _ => l.world_center(),
        })
    };
    let enter = move || studio.hot.set(Some(name.to_string()));
    let leave = move || {
        if studio.hot.with_untracked(|h| h.as_deref() == Some(name)) {
            studio.hot.set(None);
        }
    };
    let cells = columns
        .iter()
        .map(|&i| {
            view! {
                <div class=format!("mx-cell mx-derived col-{}", XYZ[i]) id=format!("param-{name}-{}", XYZ[i])>
                    {move || values().map(|v| fmt(v[i])).unwrap_or_default()}
                </div>
            }
        })
        .collect_view();
    view! {
        <div class="mx-row mx-derived-row" id=format!("param-{name}") on:mouseenter=move |_| enter() on:mouseleave=move |_| leave()>
            <div class="mx-label">
                <div class="p-label">
                    <span class="p-title">
                        <span class="p-name">{label}</span>
                        <span class="unit-chip">"mm"</span>
                        <span class="badge">{t!("derived")}</span>
                    </span>
                    <code class="p-env">{name}</code>
                </div>
            </div>
            {cells}
            <div></div>
        </div>
    }
}
