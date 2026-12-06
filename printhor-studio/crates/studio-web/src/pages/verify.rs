//! Step 8: verify and calibrate the machine. Guided tests over the serial console, in the order a
//! new machine needs them: end-stops, directions, extrusion, positioning, heaters, speed. Each one
//! says what to look at, sends a few G-codes and asks what happened; what it finds can be applied
//! at once (`M92`, `M851`... then `M500`) and to the configuration (the next build).
//!
//! Safety first (see `studio_core::verify`):
//! - a STOP button (and the Esc key) always visible: `M112` past the queue of commands, whatever
//!   runs; then everything is off and the position lost, until Resume (`M999`) and a new homing;
//! - no move until the position is known: homed (`G28`), or set by hand in the middle of every
//!   axis (`G92`) for the direction test, which runs before any homing; releasing the motors or
//!   stopping forgets it;
//! - short, slow, relative moves (the firmware keeps them inside the travel), capped temperatures,
//!   and the heaters turned off when leaving the page.

use leptos::prelude::*;
use leptos::task::spawn_local;
use std::collections::BTreeSet;
use std::future::Future;
use studio_core::catalog::ParamValue;
use studio_core::geometry::GeometryLayout;
use studio_core::settings::gcode_number;
use studio_core::verify::{
    self, Endstops, JOG_FEED, JOG_FEED_Z, MAX_BED, MAX_HOT_END, Temps, ThermistorState, e_steps, jog, middle_of_travel,
    parse_m105, parse_m114, parse_m119, parse_m802, parse_pid, parse_probe_z, plausible_room_temp, probe_z_after_paper,
    shift_origin, spread, tramming_corners, Dynamics, Extrusion, NOZZLES, SpeedProfile, dynamics_command, extruder_dynamics,
    speed_test_moves, speed_test_z_stroke,
};

use crate::app::{Studio, use_studio};
use crate::console::{self, LineKind, request as send, send_all};
use crate::glue;
use crate::pages::{IndexEntry, PageHead, SectionIndex};
use crate::route::{Route, Step};
use crate::storage;

const XYZ: [char; 3] = ['X', 'Y', 'Z'];
/// Long commands (a homing, a 100 mm extrusion): every line of the board restarts the wait
const LONG_MS: u32 = 180_000;
const SHORT_MS: u32 = 10_000;

/// The state of the session, shared by the sections
#[derive(Clone, Copy)]
struct Ctx {
    studio: Studio,
    /// What runs now (the buttons wait meanwhile)
    busy: RwSignal<Option<String>>,
    /// After STOP: everything is off until Resume
    stopped: RwSignal<bool>,
    /// The position is known: homed
    homed: RwSignal<bool>,
    /// The position is known: set by hand in the middle of the axes (direction test)
    middle: RwSignal<bool>,
    /// A test set a temperature: the heaters are turned off when leaving
    heated: StoredValue<bool>,
    /// The configuration changed during the calibration: build and flash again
    changed: RwSignal<bool>,
    /// The page is shown (the polls end with it)
    alive: StoredValue<bool>,
    /// The sections the user marked done (kept in the browser, by machine)
    done: RwSignal<BTreeSet<String>>,
    /// The machine the progress belongs to (the name of the configuration)
    machine: StoredValue<String>,
}

impl Ctx {
    fn idle(&self) -> bool {
        self.busy.with(|b| b.is_none()) && !self.stopped.get() && self.studio.console.is_open()
    }

    fn can_move(&self) -> bool {
        self.idle() && (self.homed.get() || self.middle.get())
    }

    /// The position is no longer known (motors released, stopped)
    fn forget_position(&self) {
        self.homed.set(false);
        self.middle.set(false);
    }

    /// The page is still shown. The background loops wake up after a sleep, maybe once the page
    /// (and its signals) is gone: they ask this first, which never panics
    fn alive(&self) -> bool {
        self.alive.try_get_value().unwrap_or(false)
    }

    fn is_done(&self, section: &str) -> bool {
        self.done.with(|d| d.contains(section))
    }

    /// Marks a section done (or not), kept in the browser
    fn set_done(&self, section: &str, on: bool) {
        self.done.update(|d| {
            if on {
                d.insert(section.to_string());
            } else {
                d.remove(section);
            }
        });
        self.done.with_untracked(|d| storage::store_verify_done(&self.machine.get_value(), d));
    }

    /// Sends commands in the background, without a note (a section marked done turns off what it
    /// left running: the heaters, the fan, the probe). They queue after whatever runs
    fn quietly(&self, commands: Vec<String>) {
        let studio = self.studio;
        if self.stopped.get_untracked() || !studio.console.is_open() {
            return;
        }
        spawn_local(async move {
            let _ = send_all(studio, &commands, SHORT_MS).await;
        });
    }
}

/// The machine of the configuration, for the progress of the calibration: its name, else the board
/// and the profile
fn machine_key(studio: Studio) -> String {
    studio.spec.with_untracked(|s| {
        s.as_ref()
            .map(|s| if s.name.is_empty() { format!("{}-{}", s.board, s.profile) } else { s.name.clone() })
            .unwrap_or_default()
    })
}

/// A message under an action: (ok, text)
type Note = RwSignal<Option<(bool, String)>>;

/// Runs an action: one at a time, its result (or why it failed) in `note`
fn act<F, Fut>(ctx: Ctx, label: String, note: Note, f: F)
where
    F: FnOnce() -> Fut + 'static,
    Fut: Future<Output = Result<String, String>> + 'static,
{
    if ctx.busy.get_untracked().is_some() || ctx.stopped.get_untracked() {
        return;
    }
    ctx.busy.set(Some(label));
    note.set(None);
    spawn_local(async move {
        let result = f().await;
        // The page may be gone meanwhile (its signals with it)
        ctx.busy.try_set(None);
        match result {
            Ok(text) => {
                note.try_set((!text.is_empty()).then_some((true, text)));
            }
            // The STOP said it already
            Err(e) if e == "stopped" => {}
            Err(e) => {
                note.try_set(Some((false, explain(&e))));
            }
        }
    });
}

/// What a failed command means, in words (printhor's error names)
fn explain(error: &str) -> String {
    if error.contains("PowerRequired") {
        t!("The machine has no power: turn it on (Before you start). {error}", error = error)
    } else if error.contains("HomingRequired") {
        t!("The position is not known: home first (Positioning), or set the middle (Directions). {error}", error = error)
    } else if error.contains("SYS_ALARM") || error.contains("halted") {
        t!("The machine is halted: resume (M999) after checking it. {error}", error = error)
    } else {
        error.to_string()
    }
}

/// The commands of an action that moves or heats: the power supply on first (`M80`, nothing
/// when on already), on a machine that switches it (PS-ON)
fn powered(studio: Studio, commands: Vec<String>) -> Vec<String> {
    if has(studio, "with-ps-on") {
        std::iter::once("M80".to_string()).chain(commands).collect()
    } else {
        commands
    }
}

fn note_view(note: Note) -> impl IntoView {
    move || {
        note.get().map(|(ok, text)| {
            view! { <p class=if ok { "ok small verify-note" } else { "field-error small verify-note" }>{text}</p> }
        })
    }
}

/// The build, when it has a feature
fn has(studio: Studio, feature: &str) -> bool {
    studio.with_resolved(|r| r.has_feature(feature)).unwrap_or(false)
}

fn layout(studio: Studio) -> Option<GeometryLayout> {
    studio.with_resolved(|r| r.geometry_layout())
}

/// The value of a vector parameter for an axis in this build
fn axis_value(studio: Studio, name: &str, axis: &str) -> Option<f64> {
    studio.with_resolved(|r| r.vector(name).get(axis).copied()).flatten()
}

/// The value of a boolean parameter in this build
fn flag(studio: Studio, name: &str) -> bool {
    studio
        .with_resolved(|r| {
            r.catalog
                .param(name)
                .and_then(|p| r.effective_value(p))
                .is_some_and(|v| matches!(v, ParamValue::Scalar(t) if t.trim() == "true"))
        })
        .unwrap_or(false)
}

/// Sets a boolean parameter in the configuration (back to the default: no override)
fn set_flag(ctx: Ctx, name: &str, value: bool) {
    let studio = ctx.studio;
    let default = studio
        .with_resolved(|r| r.catalog.param(name).and_then(|p| r.default_value(p)))
        .flatten()
        .is_some_and(|v| matches!(v, ParamValue::Scalar(t) if t.trim() == "true"));
    let name = name.to_string();
    studio.update_spec(|s| {
        if value == default {
            s.overrides.remove(&name);
        } else {
            s.overrides.insert(name, ParamValue::Scalar(value.to_string()));
        }
    });
    ctx.changed.set(true);
}

/// Sets one axis of a vector parameter in the configuration
fn set_axis(ctx: Ctx, name: &str, axis: &str, value: f64) {
    let (name, axis) = (name.to_string(), axis.to_string());
    ctx.studio.update_spec(|s| {
        let mut values = match s.overrides.remove(&name) {
            Some(ParamValue::Vector(v)) => v,
            _ => Default::default(),
        };
        values.insert(axis, gcode_number(value));
        s.overrides.insert(name, ParamValue::Vector(values));
    });
    ctx.changed.set(true);
}

/// Sets the geometry of the configuration
fn set_layout(ctx: Ctx, layout: GeometryLayout) {
    let (Some(catalog), Some(spec)) = (ctx.studio.catalog.get_untracked(), ctx.studio.spec.get_untracked()) else { return };
    let updated = {
        let Ok(r) = spec.resolve(&catalog) else { return };
        let mut updated = spec.clone();
        updated.set_geometry(&r, layout);
        updated
    };
    ctx.studio.spec.set(Some(updated));
    ctx.changed.set(true);
}

/// The current position (`M114`)
async fn position(studio: Studio) -> Result<[Option<f64>; 4], String> {
    Ok(parse_m114(&send(studio, "M114", SHORT_MS).await?))
}

/// The latest temperatures in the console (`M105`, and the reports of `M303`)
fn temps(studio: Studio) -> Temps {
    studio.console.log.with(|log| {
        log.iter()
            .rev()
            .filter(|l| matches!(l.kind, LineKind::Received | LineKind::Ok) && l.text.contains("T:"))
            .map(|l| parse_m105(&[l.text.as_str()]))
            .find(|t| t.hot_end.is_some() || t.bed.is_some())
            .unwrap_or_default()
    })
}

fn fmt(v: f64) -> String {
    format!("{v:.2}").trim_end_matches('0').trim_end_matches('.').to_string()
}

/// Polls `M105` while the page is shown and a heater is in use (one per second, when nothing else
/// runs)
fn poll_temperatures(ctx: Ctx, on: RwSignal<bool>) {
    spawn_local(async move {
        while ctx.alive() {
            if on.try_get_untracked().unwrap_or(false) && ctx.busy.get_untracked().is_none() && !ctx.stopped.get_untracked() && ctx.studio.console.is_open() {
                let _ = send(ctx.studio, "M105", SHORT_MS).await;
            }
            glue::sleep(1000).await;
        }
    });
}

#[component]
pub fn VerifyPage() -> impl IntoView {
    let studio = use_studio();
    let ctx = Ctx {
        studio,
        busy: RwSignal::new(None),
        stopped: RwSignal::new(false),
        homed: RwSignal::new(false),
        middle: RwSignal::new(false),
        heated: StoredValue::new(false),
        changed: RwSignal::new(false),
        alive: StoredValue::new(true),
        done: RwSignal::new(storage::load_verify_done(&machine_key(studio))),
        machine: StoredValue::new(machine_key(studio)),
    };
    let stop = move || {
        if !studio.console.is_open() {
            return;
        }
        ctx.stopped.set(true);
        ctx.forget_position();
        spawn_local(async move {
            let _ = console::emergency_stop(studio).await;
            ctx.busy.set(None);
        });
    };
    // Esc: the STOP from the keyboard
    let keys = window_event_listener(leptos::ev::keydown, move |ev| {
        if ev.key() == "Escape" && ctx.studio.console.is_open() {
            stop();
        }
    });
    on_cleanup(move || {
        keys.remove();
        ctx.alive.set_value(false);
        // Leaving with a heater on: off
        if ctx.heated.get_value() && studio.console.is_open() {
            spawn_local(async move {
                let _ = send(studio, "M104 S0", SHORT_MS).await;
                let _ = send(studio, "M140 S0", SHORT_MS).await;
            });
        }
    });
    let resume = move |_| {
        spawn_local(async move {
            match send(studio, verify::RESUME, SHORT_MS).await {
                Ok(_) => ctx.stopped.set(false),
                Err(e) => studio.notify(e),
            }
        });
    };

    let sections = move || {
        let mut out = vec![("start", t!("Before you start"))];
        if has(studio, "with-endstops") {
            out.push(("endstops", t!("End-stops")));
        }
        out.push(("direction", t!("Directions")));
        if has(studio, "with-e-axis") && has(studio, "with-hot-end") {
            out.push(("extrusion", t!("Extrusion")));
        }
        out.push(("positioning", t!("Positioning")));
        if has(studio, "with-hot-end") || has(studio, "with-hot-bed") {
            out.push(("heaters", t!("Heaters")));
        }
        out.push(("speed", t!("Speed and acceleration")));
        out.push(("finish", t!("Save")));
        out.push(("console", t!("Console")));
        out
    };
    let entries = Signal::derive(move || {
        sections()
            .into_iter()
            .map(|(id, label)| IndexEntry { id: id.into(), label, badge: (id != "console" && ctx.is_done(id)).then(|| "\u{2713}".to_string()) })
            .collect()
    });

    view! {
        // Always in sight, in the page head: what runs, the state after a stop, and the STOP
        <PageHead title=Step::Verify.label()>
        <div class="verify-bar" role="region" aria-label=t!("Safety")>
            <div class="verify-status">
                {move || {
                    if ctx.stopped.get() {
                        view! {
                            <span class="field-error">
                                {t!("Stopped: everything is off and the position is lost. Check the machine, then resume and home again.")}
                            </span>
                            <button class="btn btn-small" id="verify-resume" on:click=resume>{t!("Resume (M999)")}</button>
                        }
                            .into_any()
                    } else if let Some(what) = ctx.busy.get() {
                        view! { <span class="verify-running">{what}</span> }.into_any()
                    } else if !studio.console.is_open() {
                        view! { <span class="muted">{t!("Not connected")}</span> }.into_any()
                    } else {
                        view! {
                            <span class="muted">
                                {t!("Ready. STOP (or Esc) stops everything at once.")}
                                {move || if ctx.homed.get() { t!(" Homed.") } else if ctx.middle.get() { t!(" Position set by hand.") } else { String::new() }}
                            </span>
                        }
                            .into_any()
                    }
                }}
            </div>
            <button
                class="btn btn-stop"
                id="verify-stop"
                prop:disabled=move || !studio.console.is_open()
                title=t!("Emergency stop (Esc): motion, heaters, fans and tool off, motors released")
                on:click=move |_| stop()
            >
                {t!("STOP")}
            </button>
            // Connects when there is no connection (asks for the port), disconnects when there is
            <button
                class="btn btn-disconnect"
                id="verify-disconnect"
                class:btn-connect=move || !studio.console.is_open()
                prop:disabled=move || studio.console.link.with(|l| matches!(l, console::Link::Opening))
                title=move || {
                    if studio.console.is_open() {
                        t!("Close the connection to the board (the machine keeps its state)")
                    } else {
                        t!("Connect to the board (USB)")
                    }
                }
                on:click=move |_| {
                    if studio.console.is_open() {
                        ctx.busy.set(None);
                        ctx.forget_position();
                        console::disconnect(studio);
                    } else {
                        console::connect(studio);
                    }
                }
            >
                {move || match studio.console.link.get() {
                    console::Link::Open(_) => t!("Disconnect"),
                    console::Link::Opening => t!("Connecting…"),
                    _ => t!("Connect"),
                }}
            </button>
        </div>
        </PageHead>
        <div class="with-index">
            <SectionIndex step=Step::Verify entries=entries />
            <div class="sections">
                <StartSection ctx=ctx />
                <Show when=move || has(studio, "with-endstops")>
                    <EndstopsSection ctx=ctx />
                </Show>
                <DirectionSection ctx=ctx />
                <Show when=move || has(studio, "with-e-axis") && has(studio, "with-hot-end")>
                    <ExtrusionSection ctx=ctx />
                </Show>
                <PositioningSection ctx=ctx />
                <Show when=move || has(studio, "with-hot-end") || has(studio, "with-hot-bed")>
                    <HeatersSection ctx=ctx />
                </Show>
                <SpeedSection ctx=ctx />
                <FinishSection ctx=ctx />
                // What goes to the board and what it answers, and a free command line
                <console::ConsolePanel />
            </div>
        </div>
    }
}

/// A section of the page, with its "done" check: marking it done runs `on_done` (turns off what
/// the section left running in the background)
fn section(
    ctx: Ctx,
    id: &'static str,
    number: usize,
    title: String,
    intro: String,
    body: impl IntoView + 'static,
    on_done: impl Fn() + 'static,
) -> impl IntoView {
    view! {
        <section class="panel verify-section" class:verify-section-done=move || ctx.is_done(id) id=format!("section-{id}") data-spy>
            <header class="panel-head">
                <h2>{format!("{number}. {title}")}</h2>
                <label class="verify-done-check" title=t!("Mark it done when you finish it: it shows what is left (and turns off what it left running)")>
                    <input
                        type="checkbox"
                        id=format!("verify-done-{id}")
                        prop:checked=move || ctx.is_done(id)
                        on:change=move |ev| {
                            let on = event_target_checked(&ev);
                            ctx.set_done(id, on);
                            if on {
                                on_done();
                            }
                        }
                    />
                    {t!("Done")}
                </label>
            </header>
            <div class="panel-body">
                <p class="muted small intro">{intro}</p>
                {body}
            </div>
        </section>
    }
}

/// A step of a test: a number, what to do, its controls
fn step(n: &'static str, text: String, controls: impl IntoView + 'static) -> impl IntoView {
    view! {
        <div class="verify-step">
            <span class="verify-step-n">{n}</span>
            <div class="verify-step-body">
                <p>{text}</p>
                {controls}
            </div>
        </div>
    }
}

#[component]
fn StartSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    let ps_on = has(studio, "with-ps-on");
    let firmware = move || {
        studio.console.firmware.get().map(|f| {
            if f.is_printhor() {
                view! { <p class="ok small">{t!("Connected to {name} {version}.", name = f.name.clone(), version = f.version.clone().unwrap_or_default())}</p> }.into_any()
            } else {
                view! { <p class="field-error small">{t!("The board runs {name}, not printhor: these tests are for printhor.", name = f.name.clone())}</p> }.into_any()
            }
        })
    };
    let body = view! {
        <ul class="verify-rules small">
            <li>{t!("Keep a hand near STOP (or the Esc key): it stops the motion and turns the heaters off at once.")}</li>
            <li>{t!("Clear the bed and the travel of the axes. Stay by the machine during every test.")}</li>
            <li>{t!("Follow the sections in order: a motor turning the wrong way must be found before homing.")}</li>
        </ul>
        {step("1", t!("Connect to the board (USB). Everything sent and received shows in the console at the end of this page."), view! {
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-connect" prop:disabled=move || studio.console.is_open() on:click=move |_| console::connect(studio)>
                    {move || if studio.console.is_open() { t!("Connected") } else { t!("Connect") }}
                </button>
            </div>
            {firmware}
        })}
        {ps_on.then(|| step("2", t!("Power the motors and heaters (the power supply of the machine)."), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() on:click=move |_| act(ctx, t!("Power on"), note, move || async move {
                    send_all(studio, &["M80".into()], SHORT_MS).await.map(|_| t!("Powered."))
                })>{t!("Power on (M80)")}</button>
                <button class="btn" prop:disabled=move || !ctx.idle() on:click=move |_| act(ctx, t!("Power off"), note, move || async move {
                    ctx.forget_position();
                    send_all(studio, &["M81".into()], SHORT_MS).await.map(|_| t!("Powered off."))
                })>{t!("Power off (M81)")}</button>
            </div>
        }))}
        {note_view(note)}
    };
    // The power stays as the user left it
    section(ctx, "start", 0, t!("Before you start"), t!("The tests send G-codes to the running printhor and ask what you see. What they find goes to the board (and saved with M500) and, for the build settings, to the configuration: build and flash again then."), body, || {})
}

/// Releases the motors (the head can be moved by hand): the position is no longer known
fn release_button(ctx: Ctx, note: Note) -> impl IntoView {
    let studio = ctx.studio;
    view! {
        <button class="btn" prop:disabled=move || !ctx.idle() on:click=move |_| act(ctx, t!("Releasing the motors"), note, move || async move {
            ctx.forget_position();
            send_all(studio, &["M84".into()], SHORT_MS).await.map(|_| t!("Motors released: move the axes by hand."))
        })>{t!("Release the motors (M84)")}</button>
    }
}

#[component]
fn EndstopsSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    let states = RwSignal::new(Endstops::default());
    let watching = RwSignal::new(false);
    // The end-stops seen triggered while watching (they respond)
    let responded = RwSignal::new([false; 3]);
    let axes = move || studio.with_resolved(|r| r.xyz()).unwrap_or([true; 3]);
    let watch = move |_| {
        if watching.get_untracked() {
            watching.set(false);
            return;
        }
        watching.set(true);
        responded.set([false; 3]);
        spawn_local(async move {
            while ctx.alive() && watching.try_get_untracked().unwrap_or(false) && !ctx.stopped.get_untracked() && studio.console.is_open() {
                if ctx.busy.get_untracked().is_none()
                    && let Ok(lines) = send(studio, "M119", SHORT_MS).await
                {
                    let s = parse_m119(&lines);
                    states.try_set(s);
                    responded.try_update(|r| {
                        for (i, seen) in r.iter_mut().enumerate() {
                            *seen |= s.get(i) == Some(true);
                        }
                    });
                }
                glue::sleep(400).await;
            }
            watching.try_set(false);
        });
    };
    let chips = move || {
        (0..3)
            .filter(|i| axes()[*i])
            .map(|i| {
                let state = states.get().get(i);
                let (class, text) = match state {
                    Some(true) => ("chip endstop endstop-on", t!("TRIGGERED")),
                    Some(false) => ("chip endstop", t!("open")),
                    None => ("chip endstop muted", "?".to_string()),
                };
                let ok = responded.get()[i];
                view! {
                    <span class=class>
                        <strong>{XYZ[i].to_string()}</strong> " " {text} {ok.then_some(" \u{2713}")}
                    </span>
                }
            })
            .collect_view()
    };
    // At rest, every end-stop must read open: one TRIGGERED is inverted (or the head rests on it)
    let at_rest = RwSignal::new(None::<Endstops>);
    let check_rest = move |_| {
        act(ctx, t!("Reading the end-stops"), note, move || async move {
            let s = parse_m119(&send(studio, "M119", SHORT_MS).await?);
            states.set(s);
            at_rest.set(Some(s));
            Ok(String::new())
        })
    };
    let rest_result = move || {
        at_rest.get().map(|s| {
            (0..3)
                .filter(|i| axes()[*i])
                .map(|i| {
                    let name = format!("{}_ENDSTOP_INVERTED", XYZ[i]);
                    let inverted = flag(studio, &name);
                    match s.get(i) {
                        Some(true) => view! {
                            <div class="verify-finding warn-text small">
                                {t!("{axis} reads TRIGGERED with nothing pressing it: its signal is inverted (if the head is not resting on it).", axis = XYZ[i].to_string())}
                                <button class="btn btn-small" on:click={
                                    let name = name.clone();
                                    move |_| set_flag(ctx, &name, !inverted)
                                }>
                                    {t!("Invert the {axis} signal in the configuration", axis = XYZ[i].to_string())}
                                </button>
                            </div>
                        }.into_any(),
                        Some(false) => view! { <div class="ok small">{t!("{axis}: open at rest \u{2713}", axis = XYZ[i].to_string())}</div> }.into_any(),
                        None => view! { <div class="muted small">{t!("{axis}: not reported", axis = XYZ[i].to_string())}</div> }.into_any(),
                    }
                })
                .collect_view()
        })
    };
    // Where each end-stop is: at the lowest or the highest coordinate of its axis (Z homes downwards)
    let side = move |axis: usize| {
        let name = ["X_HOME_TO_MAX", "Y_HOME_TO_MAX"][axis];
        let (question, min, max) = match axis {
            0 => (
                t!("Push the head by hand until the X end-stop triggers. The tool is then at:"),
                t!("The lowest X (the left end)"),
                t!("The highest X (the right end)"),
            ),
            _ => (
                t!("Push the head (or the bed) by hand until the Y end-stop triggers. The tool is then, over the bed, at:"),
                t!("The lowest Y: the front edge of the bed (a moving bed is at the back)"),
                t!("The highest Y: the back edge of the bed (a moving bed is at the front)"),
            ),
        };
        let at_max = move || flag(studio, name);
        view! {
            <div class="verify-choice">
                <span>{question}</span>
                <button class="btn btn-small" id=format!("verify-side-{}-min", XYZ[axis]) class:selected=move || !at_max() on:click=move |_| set_flag(ctx, name, false)>{min.clone()}</button>
                <button class="btn btn-small" id=format!("verify-side-{}-max", XYZ[axis]) class:selected=at_max on:click=move |_| set_flag(ctx, name, true)>{max.clone()}</button>
            </div>
        }
    };
    let probe = has(studio, "with-probe");
    let probe_note = RwSignal::new(None);
    let stow = move || {
        act(ctx, t!("Stowing the probe"), probe_note, move || async move {
            send_all(studio, &["M402".into()], SHORT_MS).await.map(|_| t!("Stowed: did the pin go back?"))
        })
    };
    // The steps are numbered after the probe one, when there is a probe (step 0 is the probe)
    let n = move |i: usize| ["1", "2", "3", "4", "5"][i + probe as usize - 1];
    let body = view! {
        {probe.then(|| step(n(0), t!("The probe is the Z end-stop: deploy it (the pin comes out) to test it while watching, and stow it when done. Did the pin come out and go back?"), view! {
            <div class="row-actions">
                <button class="btn" id="verify-probe-deploy" prop:disabled=move || !ctx.idle() on:click=move |_| act(ctx, t!("Deploying the probe"), probe_note, move || async move {
                    send_all(studio, &["M401".into()], SHORT_MS).await.map(|_| t!("Deployed: did the pin come out?"))
                })>{t!("Deploy (M401)")}</button>
                <button class="btn" id="verify-probe-stow" prop:disabled=move || !ctx.idle() on:click=move |_| stow()>{t!("Stow (M402)")}</button>
            </div>
            {note_view(probe_note)}
        }))}
        {step(n(1), t!("Release the motors and watch the end-stops: the state of each one shows here, live."), view! {
            <div class="row-actions">
                {release_button(ctx, note)}
                <button class="btn btn-primary" id="verify-watch" prop:disabled=move || !studio.console.is_open() || ctx.stopped.get() on:click=watch>
                    {move || if watching.get() { t!("Stop watching") } else { t!("Watch the end-stops (M119)") }}
                </button>
            </div>
            <div class="verify-chips">{chips}</div>
        })}
        {step(n(2), t!("Move every head away from its end-stop, then check: every end-stop must read open."), view! {
            <div class="row-actions">
                <button class="btn" id="verify-rest" prop:disabled=move || !ctx.idle() on:click=check_rest>{t!("Check at rest")}</button>
            </div>
            {rest_result}
        })}
        {step(n(3), if probe {
            t!("Press each end-stop with a finger (or push the head against it, gently), and push the pin of the deployed probe up: it must read TRIGGERED (\u{2713} once seen). One that never triggers is unplugged or broken.")
        } else {
            t!("Press each end-stop with a finger (or push the head against it, gently): it must read TRIGGERED (\u{2713} once seen). One that never triggers is unplugged or broken.")
        }, view! { <span></span> })}
        {step(n(4), t!("Tell where each end-stop is, by where the tool is when it triggers (not by which way the bed moves): the homing goes towards it. Z always homes downwards. A homing that later runs away from its end-stop is a motor turning the wrong way (Directions), not an end-stop on the other side."), view! {
            {move || axes()[0].then(|| side(0))}
            {move || axes()[1].then(|| side(1))}
        })}
        {note_view(note)}
    };
    // Done: no more watching, and the probe stowed
    let on_done = move || {
        watching.set(false);
        if probe {
            ctx.quietly(vec!["M402".into()]);
        }
    };
    section(ctx, "endstops", 1, t!("End-stops"), t!("Whether each end-stop responds, reads open at rest (else its signal is inverted) and where it is: at the lowest or the highest position of its axis."), body, on_done)
}

#[component]
fn DirectionSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    let ready = RwSignal::new(false);
    let core_xy = studio.with_resolved(|r| r.kinematics() == studio_core::machine::Kinematics::CoreXy).unwrap_or(false);
    let axes = move || studio.with_resolved(|r| r.xyz()).unwrap_or([true; 3]);
    let set_middle = move |_| {
        act(ctx, t!("Setting the middle"), note, move || async move {
            let layout = layout(studio).ok_or_else(|| t!("No geometry"))?;
            let m = middle_of_travel(&layout);
            let words: Vec<String> = (0..3).filter(|i| axes()[*i]).map(|i| format!("{}{}", XYZ[i], gcode_number(m[i]))).collect();
            send_all(studio, &[format!("G92 {}", words.join(" "))], SHORT_MS).await?;
            ctx.middle.set(true);
            Ok(t!("The middle is set: the test moves stay well inside the travel."))
        })
    };
    let answers = RwSignal::new([None::<bool>; 3]);
    let axis_test = move |i: usize| {
        let axis = XYZ[i];
        let (good, bad) = match i {
            0 => (t!("To the right"), t!("To the left")),
            1 => (t!("The nozzle towards the back of the bed (a moving bed comes towards you)"), t!("The opposite")),
            _ => (t!("Up: the nozzle away from the bed"), t!("Down")),
        };
        let invert = format!("INVERT_{axis}_DIR");
        let invert_now = invert.clone();
        let mm = if i == 2 { 5.0 } else { 10.0 };
        let feed = if i == 2 { JOG_FEED_Z } else { JOG_FEED };
        view! {
            <div class="verify-axis">
                <button class="btn" id=format!("verify-move-{axis}") prop:disabled=move || !ctx.can_move() on:click=move |_| {
                    answers.update(|a| a[i] = None);
                    act(ctx, t!("Moving {axis} +{mm} mm", axis = axis.to_string(), mm = mm), note, move || async move {
                        let mut commands = jog(axis, mm, feed);
                        commands.push("M400".into());
                        send_all(studio, &powered(studio, commands), LONG_MS).await.map(|_| String::new())
                    })
                }>{t!("Move {axis} +{mm} mm", axis = axis.to_string(), mm = mm)}</button>
                <span class="small">{t!("Which way?")}</span>
                <button class="btn btn-small" class:selected=move || answers.get()[i] == Some(true) on:click=move |_| answers.update(|a| a[i] = Some(true))>{good}</button>
                <button class="btn btn-small" class:selected=move || answers.get()[i] == Some(false) on:click=move |_| answers.update(|a| a[i] = Some(false))>{bad}</button>
                {move || match answers.get()[i] {
                    Some(true) => view! { <span class="ok small">"\u{2713}"</span> }.into_any(),
                    Some(false) => {
                        let invert = invert_now.clone();
                        let now = flag(studio, &invert);
                        view! {
                            <button class="btn btn-small btn-primary" on:click=move |_| set_flag(ctx, &invert, !now)>
                                {t!("Invert the {axis} motor in the configuration", axis = axis.to_string())}
                            </button>
                        }.into_any()
                    }
                    None => view! { <span></span> }.into_any(),
                }}
            </div>
        }
    };
    let body = view! {
        {step("1", t!("Release the motors and move every axis by hand to about the middle of its travel (the bed too, on a moving-bed printer)."), view! {
            <div class="row-actions">{release_button(ctx, note)}</div>
        })}
        {step("2", t!("Tell the board it is in the middle: the test moves (10 mm, slow) cannot reach an end."), view! {
            <label class="verify-check">
                <input type="checkbox" id="verify-middle-ready" prop:checked=move || ready.get() on:change=move |ev| ready.set(event_target_checked(&ev)) />
                {t!("Every axis is about the middle, nothing is in the way")}
            </label>
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-set-middle" prop:disabled=move || !ctx.idle() || !ready.get() on:click=set_middle>{t!("Set the middle (G92)")}</button>
            </div>
        })}
        {step("3", t!("Move each axis and tell which way it went. Seen from the front (ENU), the tool over the work: X+ to the right, Y+ the nozzle towards the back of the bed (a moving bed comes towards you), Z+ up, away from the bed."), view! {
            {move || (0..3).filter(|i| axes()[*i]).map(axis_test).collect_view()}
            {core_xy.then(|| view! {
                <p class="small muted">{t!("Core-XY: a move along a diagonal means the motors are swapped or one is inverted. Invert the motor the table of core_xy.rs tells, build, flash and test again.")}</p>
            })}
            <p class="small muted">{t!("Did not move at all? Check the power, the motor cable and the driver current. A motor inverted in the configuration needs a new build: flash it and test again.")}</p>
        })}
        {note_view(note)}
    };
    section(ctx, "direction", 2, t!("Directions"), t!("Each motor must move its axis the positive way. Done before any homing: a motor turning the wrong way would drive the head into the frame."), body, || {})
}

#[component]
fn ExtrusionSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    let target = RwSignal::new(200.0f64);
    let polling = RwSignal::new(false);
    poll_temperatures(ctx, polling);
    let hot = move || temps(studio).hot_end;
    let warm = move || hot().is_some_and(|h| h.target > 0.0 && (h.current - h.target).abs() < 4.0);
    let heat = move |_| {
        let t = target.get_untracked().clamp(0.0, MAX_HOT_END);
        ctx.heated.set_value(true);
        polling.set(true);
        act(ctx, t!("Heating the hot-end"), note, move || async move {
            send_all(studio, &powered(studio, vec![format!("M104 S{}", gcode_number(t))]), SHORT_MS).await.map(|_| t!("Heating: wait for the temperature below."))
        })
    };
    let direction = RwSignal::new(None::<bool>);
    let steps_now = RwSignal::new(None::<f64>);
    let remaining = RwSignal::new(20.0f64);
    let new_steps = move || {
        let current = steps_now.get()?;
        e_steps(current, 100.0, 120.0 - remaining.get())
    };
    let read_steps = move || {
        spawn_local(async move {
            if let Ok(lines) = send(studio, "M503", SHORT_MS).await {
                let report = studio_core::console::parse_report(&lines);
                steps_now.set(report.get("M92").and_then(|w| w.get(&'E').copied()));
            }
        });
    };
    let extrude = move |mm: f64, feed: f64| {
        act(ctx, t!("Extruding {mm} mm", mm = mm), note, move || async move {
            // Millimetres of filament whatever the mode: a volumetric extrusion enabled (printhor
            // boots with it) is turned off for the move and back on after it, also when it fails
            let volumetric = send(studio, verify::VOLUMETRIC_QUERY, SHORT_MS).await.is_ok_and(|reply| verify::volumetric_enabled(&reply));
            let fed = send_all(studio, &powered(studio, verify::extrude(mm, feed, volumetric)), LONG_MS).await;
            let restored = match volumetric {
                true => send_all(studio, &[verify::VOLUMETRIC_ON.to_string()], SHORT_MS).await.map(|_| ()),
                false => Ok(()),
            };
            fed.and(restored).map(|_| String::new())
        })
    };
    let micro = move || axis_value(studio, "DEFAULT_MICRO_STEPS_PER_AXIS", "e");
    let body = view! {
        {step("1", t!("Heat the hot-end to the temperature of your filament (PLA about 200 \u{b0}C). The firmware does not extrude cold."), view! {
            <div class="row-actions">
                <input class="verify-number" type="number" min="0" max=MAX_HOT_END.to_string() prop:value=move || target.get().to_string() on:change=move |ev| target.set(event_target_value(&ev).parse().unwrap_or(200.0)) />
                <span class="small">"\u{b0}C"</span>
                <button class="btn btn-primary" prop:disabled=move || !ctx.idle() on:click=heat>{t!("Heat (M104)")}</button>
                <button class="btn" prop:disabled=move || !ctx.idle() on:click=move |_| act(ctx, t!("Turning the hot-end off"), note, move || async move {
                    send_all(studio, &["M104 S0".into()], SHORT_MS).await.map(|_| t!("Hot-end off."))
                })>{t!("Off")}</button>
            </div>
            <p class="small">
                {move || hot().map(|h| t!("Hot-end: {current} \u{b0}C (target {target} \u{b0}C)", current = fmt(h.current), target = fmt(h.target))).unwrap_or_default()}
                {move || warm().then(|| view! { <span class="ok">" \u{2713}"</span> })}
            </p>
        })}
        {step("2", t!("Direction: extrude 10 mm. The filament must go into the hot-end."), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() || !warm() on:click=move |_| extrude(10.0, 120.0)>{t!("Extrude 10 mm")}</button>
                <button class="btn btn-small" class:selected=move || direction.get() == Some(true) on:click=move |_| direction.set(Some(true))>{t!("It went in")}</button>
                <button class="btn btn-small" class:selected=move || direction.get() == Some(false) on:click=move |_| direction.set(Some(false))>{t!("It came out")}</button>
                {move || (direction.get() == Some(false)).then(|| {
                    let now = flag(studio, "INVERT_E_DIR");
                    view! { <button class="btn btn-small btn-primary" on:click=move |_| set_flag(ctx, "INVERT_E_DIR", !now)>{t!("Invert the extruder in the configuration")}</button> }
                })}
            </div>
        })}
        {step("3", t!("Steps per mm: mark the filament 120 mm above where it enters the extruder, extrude 100 mm (slowly, about a minute) and measure what is left from the mark to the entrance."), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() on:click=move |_| read_steps()>{t!("Read the current steps (M503)")}</button>
                <span class="small">{move || steps_now.get().map(|s| t!("Now: {steps} steps/mm", steps = fmt(s))).unwrap_or_default()}</span>
            </div>
            <div class="row-actions">
                <button class="btn btn-primary" prop:disabled=move || !ctx.idle() || !warm() on:click=move |_| extrude(100.0, 100.0)>{t!("Extrude 100 mm")}</button>
                <span class="small">{t!("Left from the mark:")}</span>
                <input class="verify-number" type="number" step="0.1" prop:value=move || remaining.get().to_string() on:change=move |ev| remaining.set(event_target_value(&ev).parse().unwrap_or(20.0)) />
                <span class="small">"mm"</span>
            </div>
            {move || new_steps().map(|s| view! {
                <p class="small">{t!("Extruded {mm} mm: the new value is {steps} steps/mm.", mm = fmt(120.0 - remaining.get()), steps = fmt(s))}</p>
                <div class="row-actions">
                    <button class="btn btn-primary" prop:disabled=move || !ctx.idle() on:click=move |_| act(ctx, t!("Applying"), note, move || async move {
                        send_all(studio, &[format!("M92 E{}", gcode_number(s)), "M500".into()], SHORT_MS).await?;
                        steps_now.set(Some(s));
                        Ok(t!("Applied and saved on the board (M92, M500)."))
                    })>{t!("Use it now and save (M92, M500)")}</button>
                    {move || micro().map(|m| view! {
                        <button class="btn" on:click=move |_| set_axis(ctx, "DEFAULT_UNITS_PER_WU", "e", s / m)>{t!("Also in the configuration")}</button>
                    })}
                </div>
            })}
        })}
        {note_view(note)}
    };
    // Done: the hot-end off, no more polling
    let on_done = move || {
        polling.set(false);
        ctx.quietly(vec!["M104 S0".into()]);
    };
    section(ctx, "extrusion", 3, t!("Extrusion"), t!("The extruder pushes the filament the right way, and as much as asked."), body, on_done)
}

#[component]
fn PositioningSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    let probe = has(studio, "with-probe");
    let pos = RwSignal::new([None::<f64>; 4]);
    let home = move |_| {
        act(ctx, t!("Homing"), note, move || async move {
            send_all(studio, &powered(studio, vec!["G28".into(), "M400".into()]), LONG_MS).await?;
            ctx.homed.set(true);
            ctx.middle.set(false);
            pos.set(position(studio).await?);
            Ok(t!("Homed."))
        })
    };
    // A jog that reads the position after it
    let jog_btn = move |axis: char, mm: f64, label: &'static str| {
        let feed = if axis == 'Z' { JOG_FEED_Z } else { JOG_FEED * 3.0 };
        view! {
            <button class="btn btn-small" prop:disabled=move || !ctx.can_move() on:click=move |_| act(ctx, t!("Moving"), note, move || async move {
                let mut commands = jog(axis, mm, feed);
                commands.push("M400".into());
                send_all(studio, &powered(studio, commands), LONG_MS).await?;
                pos.set(position(studio).await?);
                Ok(String::new())
            })>{label}</button>
        }
    };
    let pos_text = move || {
        let p = pos.get();
        (0..3).filter_map(|i| p[i].map(|v| format!("{}{}", XYZ[i], fmt(v)))).collect::<Vec<_>>().join(" ")
    };
    // Probe repeatability: three G30 at the Z probe point
    let probe_note = RwSignal::new(None);
    let repeat = move |_| {
        act(ctx, t!("Probing 3 times"), probe_note, move || async move {
            let mut zs = Vec::new();
            for _ in 0..3 {
                let lines = send_all(studio, &powered(studio, vec!["G30".into()]), LONG_MS).await?;
                zs.push(parse_probe_z(&lines).ok_or_else(|| t!("G30 reported no Z"))?);
            }
            let s = spread(&zs).unwrap_or(f64::NAN);
            let list = zs.iter().map(|z| fmt(*z)).collect::<Vec<_>>().join(", ");
            if s <= 0.02 {
                Ok(t!("Z {list}: spread {spread} mm, a good probe \u{2713}", list = list, spread = fmt(s)))
            } else {
                Err(t!("Z {list}: spread {spread} mm (more than 0.02): check the probe mount and its pin.", list = list, spread = fmt(s)))
            }
        })
    };
    // Paper test: Z where the nozzle touches
    let paper_note = RwSignal::new(None);
    let to_probe_point = move |_| {
        act(ctx, t!("Going to the probe point"), paper_note, move || async move {
            let [x, y] = studio.with_resolved(|r| r.z_probe_point()).unwrap_or([0.0, 0.0]);
            // Below Z0 allowed for the test (the soft end-stops back on when done)
            send_all(studio, &powered(studio, vec!["G90".into(), "G1 Z5 F300".into(), format!("G1 X{} Y{} F3000", gcode_number(x), gcode_number(y)), "G1 Z1 F300".into(), "M400".into(), "M211 S0".into()]), LONG_MS).await?;
            pos.set(position(studio).await?);
            Ok(t!("Slide a sheet of paper under the nozzle and lower it until the paper drags a little."))
        })
    };
    let touched = move |_| {
        act(ctx, t!("Reading Z"), paper_note, move || async move {
            let p = position(studio).await?;
            let z = p[2].ok_or_else(|| t!("M114 reported no Z"))?;
            send_all(studio, &["G1 Z5 F300".into(), "M400".into(), "M211 S1".into()], LONG_MS).await?;
            if probe {
                let old = axis_value(studio, "DEFAULT_PROBE_OFFSET_FU", "z").unwrap_or(0.0);
                let new = probe_z_after_paper(old, z);
                send_all(studio, &[format!("M851 Z{}", gcode_number(new)), "M500".into()], SHORT_MS).await?;
                set_axis(ctx, "DEFAULT_PROBE_OFFSET_FU", "z", new);
                Ok(t!("The nozzle touched at Z {z}: probe Z offset {old} \u{2192} {new} mm, applied, saved (M851, M500) and set in the configuration. Home again to use it.", z = fmt(z), old = fmt(old), new = fmt(new)))
            } else {
                let layout = layout(studio).ok_or_else(|| t!("No geometry"))?;
                set_layout(ctx, shift_origin(&layout, 2, z));
                Ok(t!("The nozzle touched at Z {z}: the Z homing point moved by {z} mm in the configuration (build and flash to use it).", z = fmt(z)))
            }
        })
    };
    // The corner: where X0 Y0 really is
    let corner_note = RwSignal::new(None);
    let to_corner = move |_| {
        act(ctx, t!("Going to X0 Y0"), corner_note, move || async move {
            send_all(studio, &powered(studio, vec!["G90".into(), "G1 Z5 F300".into(), "G1 X0 Y0 F3000".into(), "M400".into()]), LONG_MS).await?;
            pos.set(position(studio).await?);
            Ok(t!("Move the nozzle with the buttons right over where X0 Y0 must be (the G-code origin: the front left corner of the bed, as the slicers expect)."))
        })
    };
    let corner_here = move |_| {
        act(ctx, t!("Reading the position"), corner_note, move || async move {
            let p = position(studio).await?;
            let (x, y) = (p[0].unwrap_or(0.0), p[1].unwrap_or(0.0));
            let layout = layout(studio).ok_or_else(|| t!("No geometry"))?;
            set_layout(ctx, shift_origin(&shift_origin(&layout, 0, x), 1, y));
            Ok(t!("The origin is at X {x} Y {y}: the offset to origin of the geometry moved by it in the configuration (build and flash to use it).", x = fmt(x), y = fmt(y)))
        })
    };
    let tram_note = RwSignal::new(None);
    let corner_go = move |n: usize| {
        view! {
            <button class="btn btn-small" prop:disabled=move || !ctx.can_move() || !ctx.homed.get() on:click=move |_| act(ctx, t!("Going to a corner"), tram_note, move || async move {
                let layout = layout(studio).ok_or_else(|| t!("No geometry"))?;
                let c = tramming_corners(&layout, 30.0)[n];
                send_all(studio, &powered(studio, vec!["G90".into(), "G1 Z5 F300".into(), format!("G1 X{} Y{} F3000", gcode_number(c[0]), gcode_number(c[1])), "G1 Z0 F300".into(), "M400".into()]), LONG_MS).await?;
                Ok(t!("At corner {n}: turn its leveling knob until the paper drags a little, as at the probe point.", n = n + 1))
            })>{format!("{}", n + 1)}</button>
        }
    };
    let homed = move || ctx.homed.get();
    let body = view! {
        {step("1", t!("Home every axis. Only after the end-stops and the directions are right: each axis must head towards its end-stop. One that heads away has its motor inverted (Directions), not its end-stop on the other side."), view! {
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-home" prop:disabled=move || !ctx.idle() on:click=home>{t!("Home (G28)")}</button>
                <span class="small mono">{pos_text}</span>
            </div>
        })}
        {probe.then(|| step("2", t!("The probe repeats itself: three probes at the same point must agree within 0.02 mm."), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() || !homed() on:click=repeat>{t!("Probe 3 times (G30)")}</button>
            </div>
            {note_view(probe_note)}
        }))}
        {step(if probe { "3" } else { "2" }, if probe {
            t!("Z offset (paper test): at the probe point, lower the nozzle until a sheet of paper drags a little under it. The probe offset follows.")
        } else {
            t!("Z zero (paper test): lower the nozzle until a sheet of paper drags a little under it. The Z homing point follows.")
        }, view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() || !homed() on:click=to_probe_point>{t!("Go there (Z 1)")}</button>
                {jog_btn('Z', -0.1, "Z \u{2212}0.1")}
                {jog_btn('Z', -0.02, "Z \u{2212}0.02")}
                {jog_btn('Z', 0.02, "Z +0.02")}
                {jog_btn('Z', 0.1, "Z +0.1")}
                <button class="btn btn-primary" prop:disabled=move || !ctx.idle() || !homed() on:click=touched>{t!("The paper drags now")}</button>
            </div>
            {note_view(paper_note)}
        })}
        {step(if probe { "4" } else { "3" }, t!("The origin: the nozzle at X0 Y0 must be right over the G-code origin (the front left corner of the bed, as the slicers expect). Move it there with the buttons; the offset to origin follows."), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() || !homed() on:click=to_corner>{t!("Go to X0 Y0")}</button>
                {jog_btn('X', -1.0, "X \u{2212}1")}
                {jog_btn('X', -0.1, "X \u{2212}0.1")}
                {jog_btn('X', 0.1, "X +0.1")}
                {jog_btn('X', 1.0, "X +1")}
                {jog_btn('Y', -1.0, "Y \u{2212}1")}
                {jog_btn('Y', -0.1, "Y \u{2212}0.1")}
                {jog_btn('Y', 0.1, "Y +0.1")}
                {jog_btn('Y', 1.0, "Y +1")}
                <button class="btn btn-primary" prop:disabled=move || !ctx.idle() || !homed() on:click=corner_here>{t!("It is over the corner")}</button>
            </div>
            {note_view(corner_note)}
        })}
        {step(if probe { "5" } else { "4" }, t!("Bed tramming: at each corner the paper must drag the same. Visit them and turn the knob under each one."), view! {
            <div class="row-actions">
                <span class="small">{t!("Corner")}</span>
                {corner_go(0)}{corner_go(1)}{corner_go(2)}{corner_go(3)}
                <button class="btn btn-small" id="verify-tram-lift" title=t!("The tool presses the bed too hard: move it 10 mm up before turning the knob") prop:disabled=move || !ctx.can_move() on:click=move |_| act(ctx, t!("Raising Z"), tram_note, move || async move {
                    let mut commands = jog('Z', 10.0, JOG_FEED_Z);
                    commands.push("M400".into());
                    send_all(studio, &powered(studio, commands), LONG_MS).await?;
                    pos.set(position(studio).await?);
                    Ok(t!("Z raised 10 mm."))
                })>{t!("Raise Z 10 mm")}</button>
            </div>
            {note_view(tram_note)}
        })}
        {note_view(note)}
        <p class="small muted">{t!("The tool to probe offset in X and Y: measure it with a ruler (from the nozzle to the probe pin) and set it in the parameters (Tool to probe offset).")}</p>
    };
    section(ctx, "positioning", 4, t!("Positioning"), t!("The homing, the probe and the offsets: Z0 is the bed, X0 Y0 its corner."), body, || {})
}

#[component]
fn HeatersSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    let hot_end = has(studio, "with-hot-end");
    let bed = has(studio, "with-hot-bed");
    let thermistors = RwSignal::new(Vec::<verify::Thermistor>::new());
    let polling = RwSignal::new(false);
    poll_temperatures(ctx, polling);
    let read = move |_| {
        act(ctx, t!("Reading the thermistors"), note, move || async move {
            let lines = send(studio, "M802", SHORT_MS).await?;
            thermistors.set(parse_m802(&lines));
            let _ = send(studio, "M105", SHORT_MS).await;
            Ok(String::new())
        })
    };
    let table = move || {
        let list = thermistors.get();
        (!list.is_empty()).then(|| {
            let rows = list
                .into_iter()
                .map(|t| {
                    let name = if t.heater == 'B' { t!("Bed") } else { t!("Hot-end") };
                    let (class, verdict) = match t.state() {
                        ThermistorState::Open => ("field-error", t!("open: unplugged or a broken wire")),
                        ThermistorState::Short => ("field-error", t!("short: the wires touch, or a wrong connector")),
                        ThermistorState::RoomOk if plausible_room_temp(t.celsius) => ("ok", t!("right at room temperature \u{2713}")),
                        ThermistorState::RoomOk => ("warn-text", t!("right resistance, wrong temperature: check beta and the pull-up")),
                        ThermistorState::Other => ("warn-text", t!("not room temperature: warm, or another thermistor type (check beta and the nominal resistance)")),
                    };
                    view! {
                        <tr>
                            <td>{name}</td>
                            <td class="mono">{format!("{:.0} \u{3a9}", t.resistance)}</td>
                            <td class="mono">{format!("{} \u{b0}C", fmt(t.celsius))}</td>
                            <td class="mono small">{format!("{:.0} \u{3a9} @25 \u{b0}C, \u{3b2} {:.0}, pull-up {:.0} \u{3a9}", t.r25, t.beta, t.pull_up)}</td>
                            <td class=class>{verdict}</td>
                        </tr>
                    }
                })
                .collect_view();
            view! {
                <table class="verify-table small">
                    <thead><tr><th>{t!("Heater")}</th><th>{t!("Resistance")}</th><th>{t!("Temperature")}</th><th>{t!("Model")}</th><th></th></tr></thead>
                    <tbody>{rows}</tbody>
                </table>
            }
        })
    };
    let temps_text = move || {
        let t = temps(studio);
        let part = |name: String, h: Option<verify::HeaterTemp>| h.map(|h| t!("{name} {current} \u{b0}C / {target}", name = name, current = fmt(h.current), target = fmt(h.target)));
        [part(t!("Hot-end"), t.hot_end), part(t!("Bed"), t.bed)].into_iter().flatten().collect::<Vec<_>>().join(" \u{b7} ")
    };
    let he_target = RwSignal::new(200.0f64);
    let bed_target = RwSignal::new(60.0f64);
    let autotune = move |heater: i32| {
        let (target, max) = if heater < 0 { (bed_target.get_untracked(), MAX_BED) } else { (he_target.get_untracked(), MAX_HOT_END) };
        let target = target.clamp(30.0, max);
        ctx.heated.set_value(true);
        polling.set(false);
        act(ctx, t!("PID autotune (several minutes)"), note, move || async move {
            let lines = send_all(studio, &powered(studio, vec![format!("M303 E{heater} S{} C8 U1", gcode_number(target))]), LONG_MS).await?;
            let [p, i, d] = parse_pid(&lines).ok_or_else(|| t!("The autotune failed: see the console."))?;
            send_all(studio, &["M500".into()], SHORT_MS).await?;
            Ok(t!("Kp {p} Ki {i} Kd {d}: applied (U1) and saved (M500).", p = fmt(p), i = fmt(i), d = fmt(d)))
        })
    };
    let fan_note = RwSignal::new(None);
    let fan = has(studio, "with-fan-layer");
    let body = view! {
        {step("1", t!("With the heaters cold, read the thermistors: each must read about the room temperature. M802 also gives the resistance it measures, to tell an open or shorted thermistor from a wrong model."), view! {
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-thermistors" prop:disabled=move || !ctx.idle() on:click=read>{t!("Read the thermistors (M802)")}</button>
                <span class="small">{temps_text}</span>
            </div>
            {table}
        })}
        {hot_end.then(|| step("2", t!("Hot-end PID autotune: it heats and cools around the target a few times (several minutes) and sets the PID constants. Stay by the machine."), view! {
            <div class="row-actions">
                <input class="verify-number" type="number" min="30" max=MAX_HOT_END.to_string() prop:value=move || he_target.get().to_string() on:change=move |ev| he_target.set(event_target_value(&ev).parse().unwrap_or(200.0)) />
                <span class="small">"\u{b0}C"</span>
                <button class="btn" prop:disabled=move || !ctx.idle() on:click=move |_| autotune(0)>{t!("Autotune the hot-end (M303)")}</button>
            </div>
        }))}
        {bed.then(|| step("3", t!("Bed PID autotune, the same at the bed temperature (slower: the bed is big)."), view! {
            <div class="row-actions">
                <input class="verify-number" type="number" min="30" max=MAX_BED.to_string() prop:value=move || bed_target.get().to_string() on:change=move |ev| bed_target.set(event_target_value(&ev).parse().unwrap_or(60.0)) />
                <span class="small">"\u{b0}C"</span>
                <button class="btn" prop:disabled=move || !ctx.idle() on:click=move |_| autotune(-1)>{t!("Autotune the bed (M303)")}</button>
            </div>
        }))}
        {fan.then(|| step("4", t!("The layer fan must spin and stop."), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() on:click=move |_| act(ctx, t!("Fan on"), fan_note, move || async move {
                    send_all(studio, &powered(studio, vec!["M106 S128".into()]), SHORT_MS).await.map(|_| t!("Fan at half speed: does it spin?"))
                })>{t!("Fan 50% (M106)")}</button>
                <button class="btn" prop:disabled=move || !ctx.idle() on:click=move |_| act(ctx, t!("Fan off"), fan_note, move || async move {
                    send_all(studio, &["M107".into()], SHORT_MS).await.map(|_| t!("Fan off."))
                })>{t!("Off (M107)")}</button>
            </div>
            {note_view(fan_note)}
        }))}
        <div class="row-actions">
            <button class="btn" prop:disabled=move || !ctx.idle() on:click=move |_| act(ctx, t!("Heaters off"), note, move || async move {
                send_all(studio, &["M104 S0".into(), "M140 S0".into()], SHORT_MS).await.map(|_| t!("Heaters off."))
            })>{t!("All heaters off")}</button>
        </div>
        {note_view(note)}
    };
    // Done: the heaters and the fan off, no more polling
    let on_done = move || {
        polling.set(false);
        let mut commands: Vec<String> = Vec::new();
        if hot_end {
            commands.push("M104 S0".into());
        }
        if bed {
            commands.push("M140 S0".into());
        }
        if fan {
            commands.push("M107".into());
        }
        ctx.quietly(commands);
    };
    section(ctx, "heaters", 5, t!("Heaters"), t!("The thermistors read right, and the heaters hold their temperature (PID)."), body, on_done)
}

/// The parameters of the speed, the acceleration and the jerk of each axis (set at runtime by
/// [Dynamics::CODES])
const DYNAMICS: [&str; 3] = ["DEFAULT_MAX_SPEED_PS", "DEFAULT_MAX_ACCEL_PS", "DEFAULT_MAX_JERK_PS"];
/// The axes of the table of the speed test: X, Y and Z (those the build has) are tried, E is
/// computed (see [extruder_dynamics])
const DYN_AXES: [char; 4] = ['X', 'Y', 'Z', 'E'];

/// The dynamics of an axis in the configuration
fn config_dynamics(studio: Studio, axis: char) -> Option<Dynamics> {
    let axis = axis.to_ascii_lowercase().to_string();
    let value = |i: usize| axis_value(studio, DYNAMICS[i], &axis);
    Some(Dynamics::new(value(0)?, value(1)?, value(2)?))
}

/// The value of a number parameter in this build
fn scalar(studio: Studio, name: &str) -> Option<f64> {
    studio
        .with_resolved(|r| {
            r.catalog.param(name).and_then(|p| r.effective_value(p)).and_then(|v| match v {
                ParamValue::Scalar(t) => t.trim().parse::<f64>().ok(),
                _ => None,
            })
        })
        .flatten()
}

/// Reads the limits of the board (`M503`): the dynamics of X, Y, Z and E (what M203, M201 and
/// M800 set since its firmware was built; the others are kept) and its retraction
async fn read_limits(studio: Studio, board: RwSignal<[Option<Dynamics>; 4]>, extrusion: RwSignal<Extrusion>) -> Result<(), String> {
    let report = studio_core::console::parse_report(&send(studio, "M503", SHORT_MS).await?);
    board.try_update(|b| {
        for (i, axis) in DYN_AXES.iter().enumerate() {
            if let Some(d) = Dynamics::of_report(&report, *axis) {
                b[i] = Some(d);
            }
        }
    });
    extrusion.try_update(|e| *e = e.with_report(&report));
    Ok(())
}

fn profile_label(p: SpeedProfile) -> String {
    match p {
        SpeedProfile::Board => t!("The limits of the board"),
        SpeedProfile::Low => t!("Low speed: quality"),
        SpeedProfile::Medium => t!("Medium speed: everyday printing"),
        SpeedProfile::High => t!("High speed: fast drafts"),
        SpeedProfile::Custom => t!("Custom"),
    }
}

fn profile_hint(p: SpeedProfile) -> String {
    match p {
        SpeedProfile::Board => t!("What the board runs at now (M203, M201, M800)."),
        SpeedProfile::Low => t!("Fine details and overhangs, at low acceleration."),
        SpeedProfile::Medium => t!("The usual speed and acceleration of a well built printer."),
        SpeedProfile::High => t!("The frame and the motors near their limits."),
        SpeedProfile::Custom => t!("Your values: edit any of them."),
    }
}

/// The speed (0), the acceleration (1) or the jerk (2), with its unit
fn dynamics_label(i: usize) -> (String, &'static str) {
    match i {
        0 => (t!("Speed"), "mm/s"),
        1 => (t!("Acceleration"), "mm/s\u{b2}"),
        _ => (t!("Jerk"), "mm/s\u{b3}"),
    }
}

#[component]
fn SpeedSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    let answer = RwSignal::new(None::<u8>);
    let has_e = has(studio, "with-e-axis");
    // The rows tried: X, Y and Z
    let rows = if has(studio, "with-z-axis") { 3 } else { 2 };
    // The limits of the board: the ones of the configuration until it reports its own (M503)
    let board = RwSignal::new(DYN_AXES.map(|axis| config_dynamics(studio, axis)));
    let filament = scalar(studio, "DEFAULT_FILAMENT_DIAMETER_MM").filter(|d| *d > 0.0);
    let extrusion = RwSignal::new(Extrusion { filament: filament.unwrap_or(Extrusion::default().filament), ..Extrusion::default() });
    let nozzle = RwSignal::new(Extrusion::default().nozzle);
    let profile = RwSignal::new(SpeedProfile::Board);
    // What the test tries: the limits of the board at first
    let fallback = |i: usize| match i {
        2 => Dynamics::new(10.0, 200.0, 2500.0),
        _ => Dynamics::new(100.0, 1000.0, 10_000.0),
    };
    let table: [RwSignal<Dynamics>; 3] = std::array::from_fn(|i| RwSignal::new(board.get_untracked()[i].unwrap_or(fallback(i))));
    // X and Y edited together (the usual), unless the board has different limits for them
    let linked = RwSignal::new(table[0].get_untracked() == table[1].get_untracked());
    let keep_speeds = RwSignal::new(false);
    // The extruder: computed from X and Y, never edited
    let e_limits = Memo::new(move |_| extruder_dynamics(table[0].get().max(table[1].get()), &Extrusion { nozzle: nozzle.get(), ..extrusion.get() }));
    let cap = move |i: usize| board.with(|b| b[i].map(|d| d.speed));
    let cap_untracked = move |i: usize| board.with_untracked(|b| b[i].map(|d| d.speed));
    // The target speed of the profile is above the maximum of the board: the speed is capped
    let capped_preset = move |i: usize| profile.get().preset(DYN_AXES[i]).zip(cap(i)).is_some_and(|(p, max)| p.speed > max);

    // The table with the values of a profile: the presets, with their speeds capped by the maxima
    // of the board
    let show_profile = move |p: SpeedProfile| {
        profile.set(p);
        let limits = board.get_untracked();
        for i in 0..rows {
            let values = match p {
                SpeedProfile::Board => limits[i],
                SpeedProfile::Custom => Some(table[i].get_untracked()),
                _ => p.preset(DYN_AXES[i]),
            };
            if let Some(v) = values {
                table[i].set(v.capped(limits[i].map(|d| d.speed)));
            }
        }
        // A target speed is the same for X and Y (each one capped by its own maximum); the board
        // may have different limits for them
        match p {
            SpeedProfile::Board => linked.set(table[0].get_untracked() == table[1].get_untracked()),
            SpeedProfile::Custom => {}
            _ => linked.set(true),
        }
    };
    // The limits of the board as soon as it is connected: the maxima of the speeds
    let read = StoredValue::new(false);
    Effect::new(move |_| {
        if !studio.console.is_open() {
            read.set_value(false);
        } else if !read.get_value() && !ctx.stopped.get_untracked() {
            read.set_value(true);
            spawn_local(async move {
                if read_limits(studio, board, extrusion).await.is_ok() && ctx.alive() {
                    show_profile(profile.get_untracked());
                }
            });
        }
    });
    // A value typed in the table: the speeds never above the maximum of the board; X and Y
    // together when linked. Any edit makes the profile custom
    let edit = move |row: usize, col: usize, text: String| {
        let Some(value) = text.trim().parse::<f64>().ok().filter(|v| v.is_finite() && *v > 0.0) else {
            note.set(Some((false, t!("The value must be above 0."))));
            // The input shows the value again
            table[row].update(|_| {});
            return;
        };
        note.set(None);
        let edited = match linked.get_untracked() && row < 2 {
            true => vec![0, 1],
            false => vec![row],
        };
        for i in edited {
            let wanted = table[i].get_untracked().with(col, value);
            let capped = wanted.capped(cap_untracked(i));
            if capped.speed < wanted.speed {
                note.set(Some((false, t!("{axis}: {speed} mm/s is above the maximum speed of the board, {max} mm/s: capped.", axis = DYN_AXES[i], speed = fmt(value), max = fmt(capped.speed)))));
            }
            table[i].set(capped);
        }
        profile.set(SpeedProfile::Custom);
    };
    let link = move |on: bool| {
        linked.set(on);
        let x = table[0].get_untracked().capped(cap_untracked(1));
        if on && x != table[1].get_untracked() {
            table[1].set(x);
            profile.set(SpeedProfile::Custom);
        }
    };
    let home = move |_| {
        act(ctx, t!("Homing"), note, move || async move {
            send_all(studio, &powered(studio, vec!["G28".into(), "M400".into()]), LONG_MS).await?;
            ctx.homed.set(true);
            ctx.middle.set(false);
            Ok(t!("Homed."))
        })
    };
    let run = move |factor: f64| {
        answer.set(None);
        act(ctx, t!("Speed test"), note, move || async move {
            let layout = layout(studio).ok_or_else(|| t!("No geometry"))?;
            // The limits of the board now: the maxima of the speeds, and what it gets back after
            // the test
            read_limits(studio, board, extrusion).await?;
            show_profile(profile.get_untracked());
            let tried: Vec<(char, Dynamics)> = (0..rows).map(|i| (DYN_AXES[i], table[i].get_untracked())).collect();
            if tried.iter().any(|(_, d)| !d.is_valid()) {
                return Err(t!("The value must be above 0."));
            }
            let limits = board.get_untracked();
            let now: Option<Vec<(char, Dynamics)>> = (0..rows).map(|i| limits[i].map(|d| (DYN_AXES[i], d))).collect();
            let restore: Vec<String> = now.map(|now| vec![dynamics_command(1, &now), dynamics_command(2, &now)]).unwrap_or_default();
            // The acceleration and the jerk tried (the speeds are the feed rates of the moves)
            send_all(studio, &[dynamics_command(1, &tried), dynamics_command(2, &tried)], SHORT_MS).await?;
            let half = (layout.world_size[0].min(layout.world_size[1]) / 4.0).max(10.0);
            let z = tried.get(2).zip(speed_test_z_stroke(&layout)).map(|((_, z), stroke)| (z.speed * factor, stroke));
            let moves = speed_test_moves(&layout, half, [tried[0].1.speed * factor, tried[1].1.speed * factor], z);
            let result = send_all(studio, &powered(studio, moves), LONG_MS).await;
            // The limits of the board back, whatever happened (not after a STOP: nothing runs then)
            if !restore.is_empty() && !ctx.stopped.get_untracked() {
                let _ = send_all(studio, &restore, SHORT_MS).await;
            }
            result?;
            Ok(t!("Back at the center: is the nozzle exactly over the mark you made?"))
        })
    };
    // Lower the acceleration (1) or the jerk (2) of every axis tried, to run the test again
    let reduce = move |col: usize, factor: f64| {
        for row in table.iter().take(rows) {
            row.update(|d| *d = d.with(col, (d.get(col) * factor).round().max(1.0)));
        }
        profile.set(SpeedProfile::Custom);
        answer.set(None);
        note.set(Some((true, t!("Lowered in the table: run the test again."))));
    };
    // The values tried, as the limits of the machine: on the board (saved) and in the
    // configuration. The acceleration and the jerk of X, Y, Z; E all of its own; the speeds of X,
    // Y, Z when asked (they are never above the maxima: they can only lower them)
    let keep = move |_| {
        let with_speeds = keep_speeds.get_untracked();
        act(ctx, t!("Keeping the limits"), note, move || async move {
            let mut axes: Vec<(char, Dynamics)> = (0..rows).map(|i| (DYN_AXES[i], table[i].get_untracked().capped(cap_untracked(i)))).collect();
            if has_e {
                axes.push(('E', e_limits.get_untracked()));
            }
            if axes.iter().any(|(_, d)| !d.is_valid()) {
                return Err(t!("The value must be above 0."));
            }
            let speeds: Vec<(char, Dynamics)> = axes.iter().filter(|(axis, _)| with_speeds || *axis == 'E').copied().collect();
            let mut commands = vec![dynamics_command(1, &axes), dynamics_command(2, &axes)];
            if !speeds.is_empty() {
                commands.push(dynamics_command(0, &speeds));
            }
            send_all(studio, &[commands.clone(), vec!["M500".to_string()]].concat(), SHORT_MS).await?;
            for (axis, d) in &axes {
                let name = axis.to_ascii_lowercase().to_string();
                set_axis(ctx, DYNAMICS[1], &name, d.accel);
                set_axis(ctx, DYNAMICS[2], &name, d.jerk);
                if speeds.iter().any(|(s, _)| s == axis) {
                    set_axis(ctx, DYNAMICS[0], &name, d.speed);
                }
            }
            // What the board has now
            board.update(|b| {
                for (axis, d) in &axes {
                    if let Some(i) = DYN_AXES.iter().position(|a| a == axis) {
                        let kept_speed = speeds.iter().any(|(s, _)| s == axis);
                        let speed = b[i].filter(|_| !kept_speed).map_or(d.speed, |old| old.speed);
                        b[i] = Some(Dynamics { speed, ..*d });
                    }
                }
            });
            Ok(t!("{commands}: applied, saved (M500) and set in the configuration.", commands = commands.join(", ")))
        })
    };
    // The speed of X and Y tried, as the default travel speed: a build setting (no runtime command)
    let set_travel = move |_| {
        let v = table[0].get_untracked().speed.min(table[1].get_untracked().speed);
        ctx.studio.update_spec(|s| {
            s.overrides.insert("DEFAULT_TRAVEL_SPEED_PS".into(), ParamValue::Scalar(gcode_number(v)));
        });
        ctx.changed.set(true);
        note.set(Some((true, t!("Travel speed {v} mm/s set in the configuration: build and flash to use it.", v = gcode_number(v)))));
    };
    let has_travel = studio.with_resolved(|r| r.params().iter().any(|p| p.name == "DEFAULT_TRAVEL_SPEED_PS")).unwrap_or(false);
    let cell = move |row: usize, col: usize| {
        let axis = DYN_AXES[row];
        let (label, unit) = dynamics_label(col);
        view! {
            <td>
                <input
                    class="verify-number"
                    type="number"
                    min="0"
                    step="any"
                    id=format!("verify-dyn-{}-{}", axis.to_ascii_lowercase(), ["speed", "accel", "jerk"][col])
                    aria-label=format!("{axis} {label} ({unit})")
                    prop:value=move || fmt(table[row].get().get(col))
                    on:change=move |ev| edit(row, col, event_target_value(&ev))
                />
                {(col == 0).then(|| view! {
                    <span
                        class="small verify-dyn-cap"
                        class:warn-text=move || capped_preset(row)
                        title=t!("The maximum speed of the board (M203): the test never goes above it")
                    >
                        {move || cap(row).map(|max| format!("\u{2264} {}", fmt(max)))}
                    </span>
                })}
            </td>
        }
    };
    let table_view = view! {
        <div class="verify-axis">
            <label class="small verify-dyn-label" for="verify-speed-profile">{t!("Target speed")}</label>
            <select id="verify-speed-profile" on:change=move |ev| {
                if let Some(p) = SpeedProfile::from_id(&event_target_value(&ev)) {
                    note.set(None);
                    show_profile(p);
                }
            }>
                {SpeedProfile::ALL
                    .into_iter()
                    .map(|p| view! { <option value=p.id() prop:selected=move || profile.get() == p>{profile_label(p)}</option> })
                    .collect_view()}
            </select>
            <span class="small muted">{move || profile_hint(profile.get())}</span>
        </div>
        <div class="verify-dyn-wrap">
            <table class="verify-table verify-dyn-table">
                <thead>
                    <tr>
                        <th></th>
                        {(0..3)
                            .map(|col| {
                                let (label, unit) = dynamics_label(col);
                                view! { <th>{label}" "<span class="small muted">{unit}</span></th> }
                            })
                            .collect_view()}
                    </tr>
                </thead>
                <tbody>
                    {(0..rows)
                        .map(|row| view! {
                            <tr>
                                <th scope="row">{DYN_AXES[row].to_string()}</th>
                                {cell(row, 0)}
                                {cell(row, 1)}
                                {cell(row, 2)}
                            </tr>
                        })
                        .collect_view()}
                    {has_e.then(|| view! {
                        <tr class="verify-dyn-auto" title=t!("Computed by the studio from X and Y: see below")>
                            <th scope="row">"E"<span class="verify-dyn-badge">{t!("auto")}</span></th>
                            {(0..3)
                                .map(|col| view! {
                                    <td>
                                        <span class="verify-dyn-value" id=format!("verify-dyn-e-{}", ["speed", "accel", "jerk"][col])>
                                            {move || fmt(e_limits.get().get(col))}
                                        </span>
                                    </td>
                                })
                                .collect_view()}
                        </tr>
                    })}
                </tbody>
            </table>
        </div>
        <label class="verify-check small">
            <input type="checkbox" id="verify-dyn-linked" prop:checked=move || linked.get() on:change=move |ev| link(event_target_checked(&ev)) />
            {t!("X and Y together (editing one sets both)")}
        </label>
        {has_e.then(|| view! {
            <div class="verify-dyn-e small">
                <label>
                    {t!("Nozzle")}" "
                    <select id="verify-dyn-nozzle" on:change=move |ev| {
                        if let Ok(n) = event_target_value(&ev).parse::<f64>() {
                            nozzle.set(n);
                        }
                    }>
                        {NOZZLES
                            .into_iter()
                            .map(|n| view! { <option value=n.to_string() prop:selected=move || nozzle.get() == n>{format!("{} mm", fmt(n))}</option> })
                            .collect_view()}
                    </select>
                </label>
                <span class="muted">
                    {move || {
                        let e = Extrusion { nozzle: nozzle.get(), ..extrusion.get() };
                        t!(
                            "E follows X and Y: never slower than the largest line of the nozzle ({ratio} mm of {filament} mm filament per mm), nor than the retraction ({length} mm at {speed} mm/s).",
                            ratio = format!("{:.2}", e.max_ratio()),
                            filament = fmt(e.filament),
                            length = fmt(e.retract_length),
                            speed = fmt(e.retract_speed)
                        )
                    }}
                </span>
            </div>
        })}
        <p class="small muted">{t!("The speeds never go above the maximum of the board; the acceleration and the jerk can take any value. Only for the test: the board gets its limits back after it, unless you keep them.")}</p>
    };
    let body = view! {
        {step("1", t!("Home, then put a small mark (a piece of tape) on the bed right under the nozzle at the center."), view! {
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-speed-home" prop:disabled=move || !ctx.idle() on:click=home>{t!("Home (G28)")}</button>
                {move || ctx.homed.get().then(|| view! { <span class="ok small">{t!("Homed \u{2713}")}</span> })}
            </div>
        })}
        {step("2", match rows {
            3 => t!("Pick the target speed and run the test: three squares and their diagonals around the center, then Z up and down, at half and then at full speed. Watch and listen."),
            _ => t!("Pick the target speed and run the test: three squares and their diagonals around the center, at half and then at full speed. Watch and listen."),
        }, view! {
            {table_view}
            <div class="row-actions">
                <button class="btn" id="verify-speed-50" prop:disabled=move || !ctx.can_move() || !ctx.homed.get() on:click=move |_| run(0.5)>{t!("Run at 50%")}</button>
                <button class="btn btn-primary" id="verify-speed-100" prop:disabled=move || !ctx.can_move() || !ctx.homed.get() on:click=move |_| run(1.0)>{t!("Run at 100%")}</button>
            </div>
        })}
        {step("3", t!("How did it go?"), view! {
            <div class="row-actions">
                <button class="btn btn-small" class:selected=move || answer.get() == Some(0) on:click=move |_| answer.set(Some(0))>{t!("Smooth, back on the mark")}</button>
                <button class="btn btn-small" class:selected=move || answer.get() == Some(1) on:click=move |_| answer.set(Some(1))>{t!("Back off the mark (lost steps)")}</button>
                <button class="btn btn-small" class:selected=move || answer.get() == Some(2) on:click=move |_| answer.set(Some(2))>{t!("Shaking, knocks at the corners")}</button>
            </div>
            {move || match answer.get() {
                Some(0) => view! {
                    <p class="ok small">{t!("The motion is fine \u{2713}")}</p>
                    <div class="row-actions">
                        <button class="btn btn-small btn-primary" id="verify-speed-keep" prop:disabled=move || !ctx.idle() on:click=keep>{t!("Keep these limits")}</button>
                        <label class="verify-check small">
                            <input type="checkbox" id="verify-speed-keep-speeds" prop:checked=move || keep_speeds.get() on:change=move |ev| keep_speeds.set(event_target_checked(&ev)) />
                            {t!("The speeds too, as the maximum (M203)")}
                        </label>
                        {has_travel.then(|| view! {
                            <button class="btn btn-small" on:click=set_travel>{t!("Set as the travel speed")}</button>
                        })}
                    </div>
                    <p class="small muted">{t!("Keeps the acceleration and the jerk tried, and the limits of E, on the board (M201, M800, M203 E, then M500) and in the configuration.")}</p>
                }.into_any(),
                Some(1) => view! {
                    <p class="small">{t!("Lost steps: the acceleration is too high for the motors (or their current too low).")}</p>
                    <button class="btn btn-small btn-primary" on:click=move |_| reduce(1, 0.75)>{t!("Acceleration \u{2212}25%")}</button>
                }.into_any(),
                Some(2) => view! {
                    <p class="small">{t!("Vibrations: the jerk of the S-curve is too high for the frame.")}</p>
                    <button class="btn btn-small btn-primary" on:click=move |_| reduce(2, 0.7)>{t!("Jerk \u{2212}30%")}</button>
                }.into_any(),
                _ => view! { <span></span> }.into_any(),
            }}
        })}
        {note_view(note)}
    };
    section(ctx, "speed", 6, t!("Speed and acceleration"), t!("The machine moves smoothly at its top speed and acceleration, without losing steps."), body, || {})
}

/// Copies a text to the clipboard, saying how it went
fn copy_text(studio: Studio, text: String) {
    spawn_local(async move {
        match glue::copy(&text).await {
            Ok(()) => studio.notify(t!("Copied to the clipboard")),
            Err(error) => studio.notify(t!("Copy failed: {error}", error = error)),
        }
    });
}

#[component]
fn FinishSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    // The parameters as they are now: the configuration (every value, see
    // BuildSpec::to_json_with_all_values), its runtime settings script, and what the board has
    let spec_json = move || {
        let catalog = studio.catalog.get_untracked();
        studio.spec.with_untracked(|s| match (s.as_ref(), catalog.as_ref()) {
            (Some(s), Some(catalog)) => s.to_json_with_all_values(catalog),
            (Some(s), None) => s.to_json(),
            _ => String::new(),
        })
    };
    let settings = move || studio.with_resolved(|r| studio_core::settings::settings_gcode(r, studio_core::settings::SettingsScope::All)).unwrap_or_default();
    let stem = move || ctx.machine.get_value().replace(' ', "-");
    // The settings of the board (`M503`): the ones found at runtime (the PID) are only there
    let board_settings = move |download: bool| {
        act(ctx, t!("Reading the settings of the board"), note, move || async move {
            let lines = send(studio, "M503", SHORT_MS).await?;
            let text = lines.iter().filter(|l| !l.trim().eq_ignore_ascii_case("ok")).cloned().collect::<Vec<_>>().join("\n") + "\n";
            if download {
                glue::download_text(&format!("{}.board.gcode", stem()), &text);
            } else {
                glue::copy(&text).await?;
            }
            Ok(if download { t!("Downloaded.") } else { t!("Copied to the clipboard") })
        })
    };
    let body = view! {
        <div class="row-actions">
            <button class="btn btn-primary" prop:disabled=move || !ctx.idle() on:click=move |_| act(ctx, t!("Saving"), note, move || async move {
                send_all(studio, &["M500".into()], SHORT_MS).await.map(|_| t!("Saved on the board (M500)."))
            })>{t!("Save on the board (M500)")}</button>
            <button class="btn" prop:disabled=move || !ctx.idle() on:click=move |_| act(ctx, t!("Releasing the motors"), note, move || async move {
                ctx.forget_position();
                send_all(studio, &["M104 S0".into(), "M140 S0".into(), "M84".into()], SHORT_MS).await.map(|_| t!("Heaters off, motors released."))
            })>{t!("Finish: heaters off, motors released")}</button>
        </div>
        <p class="small muted">{t!("Keep the parameters as they are now:")}</p>
        <div class="verify-export">
            <span class="small">{t!("Configuration (.printhor.json, every parameter)")}</span>
            <button class="btn btn-small" id="verify-copy-config" on:click=move |_| copy_text(studio, spec_json())>{t!("Copy")}</button>
            <button class="btn btn-small" id="verify-download-config" on:click=move |_| glue::download_text(&format!("{}.printhor.json", stem()), &spec_json())>{t!("Download")}</button>
            <span class="small">{t!("Runtime settings of the configuration (settings.gcode)")}</span>
            <button class="btn btn-small" on:click=move |_| copy_text(studio, settings())>{t!("Copy")}</button>
            <button class="btn btn-small" on:click=move |_| glue::download_text(&format!("{}.settings.gcode", stem()), &settings())>{t!("Download")}</button>
            <span class="small">{t!("Settings of the board now (M503, with the PID found)")}</span>
            <button class="btn btn-small" prop:disabled=move || !ctx.idle() on:click=move |_| board_settings(false)>{t!("Copy")}</button>
            <button class="btn btn-small" prop:disabled=move || !ctx.idle() on:click=move |_| board_settings(true)>{t!("Download")}</button>
        </div>
        {move || ctx.changed.get().then(|| view! {
            <p class="warn-text small">
                {t!("The calibration changed the configuration: build and flash it again for the changes that need a new firmware.")}
                " "
                <a href=Route::section(Step::Review, "build").href() on:click=move |ev| {
                    ev.prevent_default();
                    studio.navigate(Route::section(Step::Review, "build"));
                }>{t!("Review & build")}</a>
            </p>
        })}
        {note_view(note)}
    };
    section(ctx, "finish", 7, t!("Save"), t!("The settings found at runtime are saved on the board (M500); the build settings are in the configuration."), body, || {})
}
