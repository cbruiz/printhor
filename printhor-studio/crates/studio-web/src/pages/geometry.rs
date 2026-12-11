//! The editor of the machine geometry (the "Machine geometry" panel of the parameters): the home
//! offset (where the world origin is in the frame), the world size (the operating area), the
//! offset to origin, the world center and the margin after the area (soft bounds, studio only). The
//! first four are the firmware parameters themselves (see `studio_core::geometry`).

use leptos::prelude::*;
use studio_core::geometry::{self, GeometryLayout};
use studio_core::spec::parse_number;

use crate::app::{Studio, use_studio};

const XYZ: [&str; 3] = ["x", "y", "z"];

/// An editable row: which field of the layout, its input name and texts
#[derive(Clone, Copy, PartialEq)]
enum Field {
    HomeOffset,
    WorldSize,
    OffsetToOrigin,
    WorldCenter,
    MarginMax,
}

impl Field {
    // The offset to origin, then the world size from it and the margin after it, then the
    // home offset and the world center that follows from them
    const ALL: [Field; 5] = [Field::OffsetToOrigin, Field::WorldSize, Field::MarginMax, Field::HomeOffset, Field::WorldCenter];

    /// The parameter (or the studio input) it sets: the element ids and the schematic links
    fn input(&self) -> &'static str {
        match self {
            Field::HomeOffset => geometry::HOME_OFFSET,
            Field::WorldSize => geometry::WORLD_SIZE,
            Field::OffsetToOrigin => geometry::HOMING_POINT,
            Field::WorldCenter => geometry::WORLD_CENTER,
            Field::MarginMax => geometry::MARGIN_MAX,
        }
    }

    /// Whether it is a firmware parameter (else a value of the studio only)
    fn is_param(&self) -> bool {
        *self != Field::MarginMax
    }

    fn label(&self) -> String {
        match self {
            Field::HomeOffset => t!("Home offset"),
            Field::WorldSize => t!("World size (operating area)"),
            Field::OffsetToOrigin => t!("Offset to origin"),
            Field::WorldCenter => t!("World center"),
            Field::MarginMax => t!("Margin after the area"),
        }
    }

    fn help(&self) -> Vec<String> {
        match self {
            Field::HomeOffset => vec![
                t!("Where the logical origin of the machine is, the point X0 Y0 Z0 of the G-code: its x, y, z from the world origin (the point the offset to origin starts from). Every Frame Units (FU) value is relative to it: the world center, the Z probe point. Drawn as a second x, y, z locator (x' y' z'), on the world origin when it is 0."),
                t!("0: the logical origin is the world origin, the corner of the world size box. Applied at boot and by M502, settable at runtime with M206 and stored with M500."),
            ],
            Field::WorldSize => vec![
                t!("The size of each axis in Frame Units (FU): the operating area, what the tool can work on (the bed of a printer, typically 220 × 220 × 220 mm, the table of a CNC, the area of a laser). Drawn as the solid frame of the schematic, from the world origin; the dashed box is the whole navigable world, from the homing point to the margin after the area."),
            ],
            Field::OffsetToOrigin => vec![
                t!("The physical distance from the point of minimum travel of each axis (left, front, bottom), the homing point, where an end-stop at the minimum is, to the world origin (0, 0, 0 in world units, the corner of the world size box), in World Units. Drawn as a vector from the homing point to the x, y, z locator of the world origin."),
                t!("0: the homing point is the world origin. Negative: the end-stop is before the world size box (an end-stop 17.3 mm to the left of the bed: -17.3)."),
            ],
            Field::WorldCenter => vec![
                t!("Computed, read-only: the center of the bounding box of the operating area (the world size box), from the position of the home offset, the logical origin: half the world size minus the home offset. In Frame Units (FU)."),
                t!("Used by the robot kinematics (anthropomorphic arm, the legs of a quadruped): the G-code coordinates are relative to it, so X0 Y0 Z0 is the tool at the center (the rest pose). Cartesian and Core-XY machines do not compute any position from it: the firmware only reports it at boot."),
            ],
            Field::MarginMax => vec![
                t!("How far each axis may travel towards a coordinate beyond the world size: to the right (X), to the back (Y), above (Z). It will define the soft bounds; the firmware does not use it yet (the studio keeps it in the configuration). Drawn as an arrow from the area to the end of the travel."),
            ],
        }
    }

    /// The side of each axis the field is on
    fn sides(&self) -> [Option<String>; 3] {
        match self {
            Field::MarginMax => [Some(t!("right")), Some(t!("back")), Some(t!("top"))],
            _ => [None, None, None],
        }
    }

    /// Computed, not edited (shown read-only)
    fn read_only(&self) -> bool {
        *self == Field::WorldCenter
    }

    fn get(&self, l: &GeometryLayout) -> [f64; 3] {
        match self {
            Field::HomeOffset => l.home_offset,
            Field::WorldSize => l.world_size,
            Field::OffsetToOrigin => l.homing_point,
            // The center of the world size box, from the logical origin
            Field::WorldCenter => l.box_center(),
            Field::MarginMax => l.margin_max,
        }
    }

    fn set(&self, l: &mut GeometryLayout, axis: usize, v: f64) {
        match self {
            Field::HomeOffset => l.home_offset[axis] = v,
            Field::WorldSize => l.world_size[axis] = v,
            Field::OffsetToOrigin => l.homing_point[axis] = v,
            Field::WorldCenter => l.world_center[axis] = v,
            Field::MarginMax => l.margin_max[axis] = v,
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

/// Applies a change of the layout, if valid (else the problems)
fn update(studio: Studio, change: impl FnOnce(&mut GeometryLayout)) -> Result<(), String> {
    let (Some(catalog), Some(spec)) = (studio.catalog.get_untracked(), studio.spec.get_untracked()) else { return Ok(()) };
    let updated = {
        let r = spec.resolve(&catalog).map_err(|e| e.to_string())?;
        let mut layout = r.geometry_layout();
        change(&mut layout);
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

/// Applies a value
fn apply(studio: Studio, field: Field, axis: usize, text: &str) -> Result<(), String> {
    let value = parse_number(text.trim()).ok_or_else(|| t!("Not a number"))?;
    update(studio, |l| field.set(l, axis, value))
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
    // The home offset only when the build compiles it
    let has_home_offset = studio.with_resolved(|r| r.params().iter().any(|p| p.name == geometry::HOME_OFFSET)).unwrap_or(false);
    let rows = Field::ALL.into_iter().filter(|f| *f != Field::HomeOffset || has_home_offset).map(|field| view! { <FieldRow field=field columns=columns.clone() /> }).collect_view();
    view! {
        <div class="geometry-enu">
            <strong>{t!("Coordinates: ENU")}</strong>
            " "
            {t!("(East, North, Up; right-handed), seen from the front of the machine, as positions of the tool over the work: X+ to the right (east), Y+ towards the back of the bed (north), Z+ up, away from the bed. So the travel minimum is on the left (X), at the front edge of the bed (Y) and below (Z), and the margin after the area on the right, at the back and above. On a moving bed printer Y is still the nozzle over the bed: Y+ brings the bed towards you, and the Y minimum is the bed at the back. The end-stops are where the travel ends: at its minimum (left, front edge, bottom) unless X or Y homes towards the maximum (End-stops and homing).")}
        </div>
        <div class="geometry-enu">
            <strong>{t!("Units: WU and FU")}</strong>
            " "
            {t!("A name ending in _WU is in World Units: a magnitude of the machine, not tied to any point (the world size, the offset to origin). One ending in _FU is in Frame Units: a coordinate relative to the logical origin X0 Y0 Z0, which the home offset places from the world origin (the world center, the probe offset, the Z probe point). Both in mm.")}
        </div>
        <div class="matrix-wrap">
            <div class="matrix" style=format!("--mx-n: {n}")>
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
            if field.read_only() {
                return view! {
                    <div class=format!("mx-cell mx-derived col-{}", XYZ[i]) id=format!("param-{name}-{}", XYZ[i]) title=t!("Computed: the center of the world size box, from the home offset")>
                        {value}
                    </div>
                }
                .into_any();
            }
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
            .into_any()
        })
        .collect_view();
    let badge = if !field.is_param() {
        Some(view! { <span class="badge">{t!("studio only")}</span> }.into_any())
    } else if field.read_only() {
        Some(view! { <span class="badge">{t!("computed")}</span> }.into_any())
    } else {
        None
    };
    let env = field.is_param().then(|| view! { <code class="p-env">{name}</code> });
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
                        {badge}
                        <button
                            class="info-btn"
                            title=t!("Explain")
                            aria-expanded=move || open.get().to_string()
                            on:click=move |_| open.update(|o| *o = !*o)
                        >
                            "i"
                        </button>
                    </span>
                    {env}
                </div>
            </div>
            {cells}
            <div></div>
        </div>
        {move || error.get().map(|e| view! { <div class="p-help p-error">{e}</div> })}
        {move || open.get().then(|| view! { <div class="p-help">{field.help().into_iter().map(|p| view! { <p>{p}</p> }).collect_view()}</div> })}
    }
}
