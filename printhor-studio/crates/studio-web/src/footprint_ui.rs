//! The firmware footprint in the UI: flash/RAM meters, the cost of each feature, the breakdown of
//! an estimate. The figures come from `studio_core::footprint` (measured builds).

use leptos::prelude::*;
use studio_core::footprint::{self, Cost, Estimate, PartKind, Slope, kb, signed_kb};

use crate::app::use_studio;
use crate::pages::Issues;

/// The flash and RAM of the configuration, two indicators each: the estimate (from the measured
/// builds) and the real build of the configuration, once built (or loaded prebuilt). The real one
/// prevails: the colour of the meter and the warnings are its own
#[component]
pub fn FootprintMeters(#[prop(optional)] compact: bool) -> impl IntoView {
    let studio = use_studio();
    move || {
        let estimate = studio.estimate();
        let built = studio.built_size();
        if estimate.is_none() && built.is_none() {
            return None;
        }
        let (flash_capacity, ram_capacity) = match &estimate {
            Some(e) => (e.flash_capacity, e.ram_capacity),
            None => studio.capacity()?,
        };
        let exact = estimate.as_ref().is_some_and(|e| e.exact);
        let name = built.as_ref().map(|b| b.name.clone()).unwrap_or_default();
        Some(view! {
            <div class="meters" class:compact=compact>
                {meter(
                    t!("Flash"),
                    estimate.as_ref().map(|e| (e.flash, e.code)),
                    built.as_ref().map(|b| (b.flash, b.code)),
                    flash_capacity as u64,
                    footprint::FLASH_WARN,
                    exact,
                    name.clone(),
                )}
                {meter(
                    t!("Static RAM"),
                    estimate.as_ref().map(|e| (e.ram, None)),
                    built.as_ref().and_then(|b| b.ram).map(|ram| (ram, None)),
                    ram_capacity as u64,
                    footprint::RAM_WARN,
                    exact,
                    name,
                )}
            </div>
        })
    }
}

fn level(ratio: f64, warn_at: f64) -> &'static str {
    if ratio > 1.0 {
        "over"
    } else if ratio > warn_at {
        "warn"
    } else {
        ""
    }
}

/// One indicator of a meter: its label, figure and bar. `code`: where the code ends in the flash
/// (`.text`): the bar splits it from the constant data and the initial values of the variables
/// after it (`.rodata`, `.data`), each with its size
#[allow(clippy::too_many_arguments)]
fn indicator(label: String, used: u64, code: Option<u64>, capacity: u64, warn_at: f64, about: &str, class: &'static str, title: String) -> impl IntoView + use<> {
    let ratio = used as f64 / capacity.max(1) as f64;
    // The name of the meter for screen readers: its label
    let meter_name = label.clone();
    let percent = |bytes: u64| bytes as f64 / capacity.max(1) as f64 * 100.0;
    let code = code.map(|code| code.min(used));
    // The code as the fill, the data after it as its own segment (up to the end of the bar)
    let fill = match code {
        Some(code) => percent(code).min(100.0),
        None => (ratio * 100.0).min(100.0),
    };
    let data = code.map(|code| {
        let left = percent(code).min(100.0);
        let width = (percent(used) - left).clamp(0.0, 100.0 - left);
        view! { <div class="meter-fill-data" style=format!("left: {left:.1}%; width: {width:.1}%")></div> }
    });
    let split = code.map(|code| {
        view! {
            <div class="meter-split small muted" title=t!("The code (.text), then the constant data and the initial values of the variables (.rodata, .data), copied to RAM at boot")>
                <span class="meter-swatch meter-swatch-text"></span>
                {format!(".text {}", kb(code as i64))}
                <span class="meter-swatch meter-swatch-data"></span>
                {format!(".rodata + .data {}", kb(used.saturating_sub(code) as i64))}
            </div>
        }
    });
    view! {
        <div class=format!("meter-indicator {class} {}", level(ratio, warn_at)) title=title>
            <div class="meter-text">
                <span class="meter-kind">{label}</span>
                <span>
                    {format!("{about}{}", kb(used as i64))}
                    <strong>{format!(" {:.0} %", ratio * 100.0)}</strong>
                </span>
            </div>
            <div class="meter-bar" role="meter" aria-label=meter_name aria-valuemin="0" aria-valuemax="100" aria-valuenow=format!("{:.0}", ratio * 100.0)>
                <div class="meter-fill" class:split=code.is_some() style=format!("width: {fill:.1}%")></div>
                {data}
                <div class="meter-mark" style=format!("left: {:.1}%", warn_at * 100.0)></div>
            </div>
            {split}
        </div>
    }
}

#[allow(clippy::too_many_arguments)]
fn meter(label: String, estimated: Option<(u64, Option<u64>)>, built: Option<(u64, Option<u64>)>, capacity: u64, warn_at: f64, exact: bool, name: String) -> impl IntoView + use<> {
    // The level of the meter: the real build's when there is one
    let shown = built.or(estimated).map_or(0, |(used, _)| used);
    let class = format!("meter {}", level(shown as f64 / capacity.max(1) as f64, warn_at));
    let estimate = estimated.map(|(used, code)| {
        indicator(
            t!("Estimated"),
            used,
            code,
            capacity,
            warn_at,
            if exact { "" } else { "\u{2248} " },
            "estimated",
            t!("From the measured builds (footprint.json): the closest one plus the measured cost of the rest"),
        )
    });
    let real = built.map(|(used, code)| {
        indicator(t!("Real"), used, code, capacity, warn_at, "", "real", t!("The firmware built for this configuration: {name}", name = name.clone()))
    });
    let pending = built.is_none().then(|| view! { <div class="meter-pending muted small">{t!("Real: once built or loaded")}</div> });
    view! {
        <div class=class>
            <div class="meter-text">
                <span class="meter-label">{label}</span>
                <span class="muted small">{t!("of {capacity}", capacity = kb(capacity as i64))}</span>
            </div>
            {estimate}
            {real}
            {pending}
        </div>
    }
}

/// The cost of a feature as a badge: `+3.1 KB · RAM +0.2 KB`, `≈` when measured on another
/// profile, red when it did not build here or would overflow the board. A failed measured build says
/// the feature does not build only when the configuration has everything that build had (what the
/// feature needs: the motion stack of a bare profile...): else it is another build
pub fn cost_badge(_feature: &str, cost: Option<Cost>, estimate: Option<&Estimate>, enabled: bool) -> AnyView {
    let Some(cost) = cost else {
        return view! { <span class="cost cost-unknown" title=t!("Not measured")>{t!("size ?")}</span> }.into_any();
    };
    if let Some(error) = cost.error.clone().filter(|_| estimate.is_some_and(|e| !e.failure_applies(&cost))) {
        return view! {
            <span
                class="cost cost-unknown"
                title=t!("Its measured build failed ({error}), but it had features this configuration does not have: not measured like this", error = error)
            >
                {t!("size ?")}
            </span>
        }
        .into_any();
    }
    if let Some(error) = cost.error {
        return view! {
            <span class="cost cost-fail" title=t!("Measured build failed on this profile: {error}", error = error)>
                {t!("does not build here")}
            </span>
        }
        .into_any();
    }
    // Would adding it overflow the board?
    let over = !enabled
        && estimate.is_some_and(|e| {
            e.flash as i64 + cost.flash > e.flash_capacity as i64 || e.ram as i64 + cost.ram > e.ram_capacity as i64
        });
    let about = if cost.approximate { "\u{2248} " } else { "" };
    let ram = if cost.ram.abs() >= 16 { format!(" \u{b7} RAM {}", signed_kb(cost.ram)) } else { String::new() };
    let title = t!(
        "Measured: {flash} flash, {ram} RAM{on}",
        flash = signed_kb(cost.flash),
        ram = signed_kb(cost.ram),
        on = if cost.approximate { t!(" (on {profile})", profile = cost.measured_on) } else { String::new() }
    );
    let tiny = cost.flash.abs() < 64 && cost.ram.abs() < 16;
    view! {
        <span class="cost" class:cost-over=over class:cost-tiny=tiny title=title>
            {if tiny { t!("no size change") } else { format!("{about}{}{ram}", signed_kb(cost.flash)) }}
            {over.then(|| t!(" \u{b7} would not fit"))}
        </span>
    }
    .into_any()
}

/// The estimated size of a choice, as two facts of its card
pub fn footprint_fact(e: &Estimate) -> impl IntoView + use<> {
    let about = if e.exact { "" } else { "\u{2248} " };
    let issues = footprint::issues(e);
    let warn = issues.iter().any(|i| matches!(i.code.as_str(), "flash-overflow" | "ram-overflow" | "flash-high" | "ram-high"));
    let failed = e.failing.first().map(|(what, error)| {
        view! {
            <dt>{t!("Build")}</dt>
            <dd class="error-text" title=error.clone()>{t!("did not build when measured ({what}): {error}", what = what, error = error)}</dd>
        }
    });
    let has_failed = failed.is_some();
    view! {
        {failed}
        <dt class:hidden=has_failed>{t!("Size")}</dt>
        <dd class:hidden=has_failed class:warn-text=warn>
            {t!(
                "{about}{flash} flash ({flash_pct} %) \u{b7} {ram} RAM ({ram_pct} %)",
                about = about,
                flash = kb(e.flash as i64),
                flash_pct = format!("{:.0}", e.flash_ratio() * 100.0),
                ram = kb(e.ram as i64),
                ram_pct = format!("{:.0}", e.ram_ratio() * 100.0)
            )}
        </dd>
    }
}

/// The RAM a unit of a sizing parameter costs: `≈ 192 B RAM each`
pub fn slope_chip(slope: Slope) -> impl IntoView {
    let about = if slope.approximate { "\u{2248} " } else { "" };
    let text = if slope.ram.abs() >= 1.0 {
        t!("{about}{bytes} B RAM per unit", about = about, bytes = format!("{:.0}", slope.ram))
    } else {
        t!("no RAM per unit")
    };
    view! { <span class="cost" title=t!("Measured RAM per unit of this value")>{text}</span> }
}

/// The review section: meters, the breakdown and the warnings
#[component]
pub fn FootprintBreakdown() -> impl IntoView {
    let studio = use_studio();
    move || {
        let Some(footprint) = studio.footprint.get() else {
            return view! {
                <p class="muted">
                    {t!("No measurements: generate catalog/footprint.json with studio-footprint and rebuild the app to get \
                     the flash and RAM estimates.")}
                </p>
            }
            .into_any();
        };
        let Some(e) = studio.estimate() else {
            return view! { <p class="muted">{t!("This profile has no measurements in footprint.json.")}</p> }.into_any();
        };
        let issues = studio.footprint_issues();
        let built = studio.built_size();
        let rows = e
            .parts
            .iter()
            .map(|part| {
                let kind = match part.kind {
                    PartKind::Base => t!("Measured build"),
                    PartKind::Feature => t!("Feature"),
                    PartKind::Param => t!("Parameter"),
                };
                let name = if part.kind == PartKind::Base { part.detail.clone() } else { part.name.clone() };
                let detail = if part.kind == PartKind::Base { String::new() } else { part.detail.clone() };
                let (flash, ram) = if part.kind == PartKind::Base {
                    (kb(part.flash), kb(part.ram))
                } else {
                    (signed_kb(part.flash), signed_kb(part.ram))
                };
                view! {
                    <tr class:approx=part.approximate>
                        <td class="muted small">{kind}</td>
                        <td>
                            <code>{name}</code>
                            {(!detail.is_empty()).then(|| view! { <span class="muted small">{format!(" \u{b7} {detail}")}</span> })}
                        </td>
                        <td class="num">{flash}</td>
                        <td class="num">{ram}</td>
                    </tr>
                }
            })
            .collect_view();
        let unknown = (!e.unknown.is_empty()).then(|| {
            view! {
                <p class="muted small">
                    {t!("Not measured (counted as zero): {features}.", features = e.unknown.join(", "))}
                </p>
            }
        });
        let source = &footprint.source;
        let rev = source.git_rev.as_deref().map(|r| format!(" @ {}", &r[..r.len().min(8)])).unwrap_or_default();
        let how = if e.exact {
            t!("Exact: a measured build matches this configuration.")
        } else {
            t!("Estimate: the closest measured build plus the measured cost of each other feature and parameter change. \
             Features interact, so the real image can differ a little; the build gives the exact figure.")
        };
        view! {
            <FootprintMeters />
            <Issues issues=issues show_info=true />
            <table class="breakdown">
                <thead>
                    <tr>
                        <th><span class="visually-hidden">{t!("Kind")}</span></th>
                        <th>{t!("Part")}</th>
                        <th class="num">{t!("Flash")}</th>
                        <th class="num">{t!("Static RAM")}</th>
                    </tr>
                </thead>
                <tbody>{rows}</tbody>
                <tfoot>
                    <tr>
                        <td></td>
                        <td>{t!("Total (estimated)")}</td>
                        <td class="num">{kb(e.flash as i64)}</td>
                        <td class="num">{kb(e.ram as i64)}</td>
                    </tr>
                    {built.map(|b| {
                        let diff = |real: u64, estimated: u64| {
                            let pct = (estimated as f64 - real as f64) / (real.max(1) as f64) * 100.0;
                            format!(" ({:+.1} %)", pct)
                        };
                        view! {
                            <tr class="real-row">
                                <td></td>
                                <td>
                                    {t!("Real build")}
                                    <span class="muted small">{format!(" \u{b7} {}", b.name)}</span>
                                    <span class="muted small">{t!(" \u{b7} estimate off by")}</span>
                                </td>
                                <td class="num">{kb(b.flash as i64)}<span class="muted small">{diff(b.flash, e.flash)}</span></td>
                                <td class="num">
                                    {match b.ram {
                                        Some(ram) => view! { {kb(ram as i64)}<span class="muted small">{diff(ram, e.ram)}</span> }.into_any(),
                                        None => view! { <span class="muted" title=t!("Not told by the build description of this firmware")>"?"</span> }.into_any(),
                                    }}
                                </td>
                            </tr>
                        }
                    })}
                </tfoot>
            </table>
            {unknown}
            <p class="muted small">
                {how}
                " "
                {t!(
                    "Measured with the {profile} profile on printhor {version}{rev}{dirty}. The RAM left after the static RAM holds the stacks.",
                    profile = footprint.cargo_profile,
                    version = source.version,
                    rev = rev,
                    dirty = if source.dirty { t!(" (modified)") } else { String::new() }
                )}
            </p>
        }
        .into_any()
    }
}
