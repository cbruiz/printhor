//! Step 8: verify and adjust the machine. Guided tests over the serial console, in the order a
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
use studio_core::mcu;
use studio_core::settings::gcode_number;
use studio_core::thermistor::{Advice, Calibration, Measurement, Refusal, calibrate, parse_value, pull_up_param};
use studio_core::verify::{
    self, Endstops, JOG_FEED, JOG_FEED_Z, Limits, Temps, ThermistorState, e_steps, jog, middle_of_travel,
    CornerReading, MeshReport, TRAMMING_INSET, TRAMMING_TOLERANCE, parse_m105, parse_m114, parse_m119, parse_m802, parse_mesh, parse_pid,
    parse_probe, parse_probe_offset, parse_probe_z, plausible_room_temp, probe_points, probe_z_after_paper, shift_origin, spread,
    tramming_corners, tramming_plan, turned_the_other_way, BedScrews, MeshCheck, ScrewTurn, TrammingPlan, PROBE_REPEATABILITY, SCREW_PITCHES,
    mesh_check, Dynamics, Extrusion, NOZZLES, SpeedProfile, dynamics_command, extruder_dynamics,
    speed_test_home, speed_test_moves, speed_test_z_stroke,
};

use crate::app::{Studio, use_studio};
use crate::console::{self, LineKind, request as send, send_all};
use crate::glue;
use crate::pages::{tip, IndexEntry, PageHead, SectionIndex};
use crate::route::{Route, Step};
use crate::storage;

const XYZ: [char; 3] = ['X', 'Y', 'Z'];
/// The steps of the jog buttons (mm), on every axis
const JOG_STEPS: [f64; 6] = [-10.0, -1.0, -0.1, 0.1, 1.0, 10.0];
/// The finer Z steps of the paper tests (mm), besides [JOG_STEPS]
const JOG_PAPER_STEPS: [f64; 2] = [-0.02, 0.02];
/// Long commands (a homing, a 100 mm extrusion): every line of the board restarts the wait
const LONG_MS: u32 = 180_000;
const SHORT_MS: u32 = 10_000;

/// Why what needs the position cannot run: it is not known
fn not_homed() -> String {
    t!("The position is not known: home first (Home, G28).")
}

/// Why an extrusion waits: the hot-end is not at its temperature
fn cold() -> String {
    t!("Heat the hot-end first and wait until it reaches the temperature (Heat, M104).")
}

/// Why the laser (or the spindle) cannot be used yet: it is not the tool selected over the mark
fn tool_not_selected() -> String {
    t!("Bring the laser/spindle to the mark first (Laser/spindle to the mark).")
}

/// Why a move needs the tool at a corner first
fn not_at_corner() -> String {
    t!("Go to a corner first (the buttons of the corners).")
}

/// The state of the session, shared by the sections
#[derive(Clone, Copy)]
struct Ctx {
    studio: Studio,
    /// What runs now (the buttons wait meanwhile)
    busy: RwSignal<Option<String>>,
    /// After STOP: everything is off until Resume
    stopped: RwSignal<bool>,
    /// The Cancel of what runs is stopping it (the buttons wait meanwhile)
    cancelling: RwSignal<bool>,
    /// What the Cancel of what runs sends after its quick stop (the heater of an autotune off)
    undo: StoredValue<Vec<String>>,
    /// What runs was cancelled (its note says so)
    cancelled: StoredValue<bool>,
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
        self.blocked().is_none()
    }

    /// Why nothing can be sent now, if it cannot (the tooltip of the controls that wait)
    fn blocked(&self) -> Option<String> {
        if self.stopped.get() {
            return Some(t!("Stopped (STOP): press Resume (M999) first."));
        }
        if self.cancelling.get() {
            return Some(t!("Wait: what was running is being cancelled."));
        }
        if let Some(what) = self.busy.get() {
            return Some(t!("Busy: {what}. Wait until it ends, or cancel it.", what = what));
        }
        self.studio.console.closed_reason()
    }

    /// Why the axes cannot move now, if they cannot: waiting, or the position not known
    fn move_blocked(&self) -> Option<String> {
        self.blocked().or_else(|| (!self.homed.get() && !self.middle.get()).then(not_homed))
    }

    /// Why what needs a homing cannot run now, if it cannot: waiting, or not homed
    fn home_blocked(&self) -> Option<String> {
        self.blocked().or_else(|| (!self.homed.get()).then(not_homed))
    }

    /// Cancels what runs: a quick stop (`M410`) past the queue of commands, whatever it waits for
    /// (a probing, a homing, a move), the machine kept on; then what the action left to undo
    fn cancel(&self) {
        let ctx = *self;
        if ctx.busy.get_untracked().is_none() || ctx.stopped.get_untracked() || ctx.cancelling.get_untracked() {
            return;
        }
        ctx.cancelling.set(true);
        ctx.cancelled.set_value(true);
        let undo = ctx.undo.get_value();
        spawn_local(async move {
            let _ = console::quick_stop(ctx.studio, &undo).await;
            ctx.cancelling.try_set(false);
        });
    }

    fn can_move(&self) -> bool {
        self.move_blocked().is_none()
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
pub(crate) fn machine_key(studio: Studio) -> String {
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
    act_undoing(ctx, label, note, Vec::new(), f)
}

/// [act], with what its Cancel sends after the quick stop (`undo`): the quick stop only ends the
/// motion
fn act_undoing<F, Fut>(ctx: Ctx, label: String, note: Note, undo: Vec<String>, f: F)
where
    F: FnOnce() -> Fut + 'static,
    Fut: Future<Output = Result<String, String>> + 'static,
{
    if ctx.busy.get_untracked().is_some() || ctx.stopped.get_untracked() || ctx.cancelling.get_untracked() {
        return;
    }
    ctx.busy.set(Some(label));
    ctx.undo.set_value(undo);
    ctx.cancelled.set_value(false);
    note.set(None);
    spawn_local(async move {
        let result = f().await;
        // The page may be gone meanwhile (its signals with it)
        ctx.busy.try_set(None);
        match result {
            Ok(text) => {
                note.try_set((!text.is_empty()).then_some((true, text)));
            }
            Err(_) if ctx.cancelled.try_get_value().unwrap_or(false) => {
                note.try_set(Some((false, t!("Cancelled."))));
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

/// The commands of a move before the leveling (the sections before it, and its homing and paper
/// test): [powered], with the bed mesh off first (`M420 S0`) on a build with it
fn unleveled(studio: Studio, commands: Vec<String>) -> Vec<String> {
    match has(studio, "with-mesh-leveling") {
        true => powered(studio, std::iter::once(verify::MESH_OFF.to_string()).chain(commands).collect()),
        false => powered(studio, commands),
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

/// The extruders of the build (`T0`...): 0 without an E axis
fn extruders(studio: Studio) -> usize {
    studio.with_resolved(|r| r.extruders()).unwrap_or(1)
}

/// The highest temperatures the tests set: what printhor accepts, from the max temperatures of the
/// build
fn limits(studio: Studio) -> Limits {
    studio.with_resolved(Limits::of).unwrap_or_default()
}

/// The commands that turn every heater of the build off
fn heaters_off(studio: Studio) -> Vec<String> {
    verify::heaters_off(has(studio, "with-hot-end"), extruders(studio), has(studio, "with-hot-bed"), has(studio, "with-chamber"))
}

/// Whether the build has the laser/spindle tool of an FDM machine (its offset from the probe, or
/// from the nozzle without one)
fn has_laser_spindle_tool(studio: Studio) -> bool {
    studio
        .with_resolved(|r| r.params().iter().any(|p| p.name == studio_core::machine::targets::LASER_SPINDLE_OFFSET))
        .unwrap_or(false)
}

/// Whether the build has a heater
fn has_heaters(studio: Studio) -> bool {
    has(studio, "with-hot-end") || has(studio, "with-hot-bed") || has(studio, "with-chamber")
}

/// Whether the MCU bench shows: the advanced view, a moving build with its metrics or its
/// micro-benchmarks
fn mcu_bench(studio: Studio) -> bool {
    studio.advanced.get() && has(studio, "with-motion") && (has(studio, "motion-metrics") || has(studio, "mcu-bench"))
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

/// Sets a numeric parameter in the configuration
fn set_number(ctx: Ctx, name: &str, value: f64) {
    let name = name.to_string();
    ctx.studio.update_spec(|s| {
        s.overrides.insert(name, ParamValue::Scalar(gcode_number(value)));
    });
    ctx.changed.set(true);
}

/// The PID parameters (Kp, Ki, Kd) of a heater as `M303 E` numbers it: the hot-end of an extruder
/// (0...), the bed (-1), the chamber (-2). `None`: a hot-end past T3, which takes the first's
fn pid_params(heater: i32) -> Option<[String; 3]> {
    let prefix = match heater {
        -2 => "CHAMBER".to_string(),
        -1 => "HOT_BED".to_string(),
        0 => "HOT_END".to_string(),
        1..=3 => format!("HOT_END_{heater}"),
        _ => return None,
    };
    Some(["KP", "KI", "KD"].map(|k| format!("{prefix}_PID_{k}")))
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
            .find(Temps::any)
            .unwrap_or_default()
    })
}

fn fmt(v: f64) -> String {
    // No "-0" for what rounds to zero
    let v = if v.abs() < 0.005 { 0.0 } else { v };
    format!("{v:.2}").trim_end_matches('0').trim_end_matches('.').to_string()
}

/// The tool to probe offset the board uses now (`M851`: X, Y, Z), which its EEPROM may have
/// changed from the configuration's
async fn board_probe_offset(studio: Studio) -> Result<Option<[Option<f64>; 3]>, String> {
    Ok(parse_probe_offset(&send(studio, verify::PROBE_OFFSET_QUERY, SHORT_MS).await?))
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
    if glue::serial_supported() {
        console::find_remembered(studio);
    }
    let ctx = Ctx {
        studio,
        busy: RwSignal::new(None),
        stopped: RwSignal::new(false),
        cancelling: RwSignal::new(false),
        undo: StoredValue::new(Vec::new()),
        cancelled: StoredValue::new(false),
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
    let off = heaters_off(studio);
    on_cleanup(move || {
        keys.remove();
        ctx.alive.set_value(false);
        // Leaving with a heater on: off
        if ctx.heated.get_value() && studio.console.is_open() {
            spawn_local(async move {
                for command in off {
                    let _ = send(studio, &command, SHORT_MS).await;
                }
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
        if has(studio, "with-z-axis") {
            out.push(("leveling", match has(studio, "with-mesh-leveling") {
                true => t!("Leveling and bed mesh"),
                false => t!("Leveling"),
            }));
        }
        if has_laser_spindle_tool(studio) {
            out.push(("laser-spindle", t!("Laser/spindle tool")));
        }
        if has_heaters(studio) {
            out.push(("heaters", t!("Heaters")));
        }
        out.push(("speed", t!("Speed and acceleration")));
        if mcu_bench(studio) {
            out.push(("mcu", t!("MCU performance")));
        }
        out.push(("finish", t!("Save")));
        out.push(("console", t!("Console")));
        out
    };
    let entries = Signal::derive(move || {
        sections()
            .into_iter()
            .map(|(id, label)| IndexEntry::new(id, label, (id != "console" && ctx.is_done(id)).then(|| "\u{2713}".to_string())))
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
                    } else if ctx.cancelling.get() {
                        view! { <span class="verify-running">{t!("Cancelling…")}</span> }.into_any()
                    } else if let Some(what) = ctx.busy.get() {
                        view! {
                            <span class="verify-running">{what}</span>
                            <button
                                class="btn btn-small"
                                id="verify-cancel"
                                title=t!("Stop what runs (M410): the motion stops, also a probing; the machine stays on")
                                on:click=move |_| ctx.cancel()
                            >
                                {t!("Cancel")}
                            </button>
                        }
                            .into_any()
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
                title=move || tip(&t!("Emergency stop (Esc): motion, heaters, fans and tool off, motors released"), studio.console.closed_reason())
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
                    let what = match studio.console.is_open() {
                        true => t!("Close the connection to the board (the machine keeps its state)"),
                        false => t!("Connect to the board (USB)"),
                    };
                    tip(&what, studio.console.opening_reason())
                }
                on:click=move |_| {
                    if studio.console.is_open() {
                        ctx.busy.set(None);
                        ctx.forget_position();
                        console::disconnect(studio);
                    } else {
                        console::connect(studio, false);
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
                <Show when=move || has(studio, "with-z-axis")>
                    <LevelingSection ctx=ctx />
                </Show>
                <Show when=move || has_laser_spindle_tool(studio)>
                    <LaserSpindleSection ctx=ctx />
                </Show>
                <Show when=move || has_heaters(studio)>
                    <HeatersSection ctx=ctx />
                </Show>
                <SpeedSection ctx=ctx />
                <Show when=move || mcu_bench(studio)>
                    <McuSection ctx=ctx />
                </Show>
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
                <button class="btn btn-primary" id="verify-connect" prop:disabled=move || studio.console.is_open() title=move || studio.console.is_open().then(|| t!("Already connected.")) on:click=move |_| console::connect(studio, false)>
                    {move || if studio.console.is_open() { t!("Connected") } else { t!("Connect") }}
                </button>
                // The last port is taken without asking; another one from the picker
                {move || (!studio.console.is_open()).then(|| studio.console.remembered.get()).flatten().map(|port| view! {
                    <button
                        class="btn"
                        id="verify-pick"
                        title=t!("The last port ({port}) is taken without asking: pick another one", port = port)
                        on:click=move |_| console::connect(studio, true)
                    >
                        {t!("Choose another port\u{2026}")}
                    </button>
                })}
            </div>
            {firmware}
        })}
        {ps_on.then(|| step("2", t!("Power the motors and heaters (the power supply of the machine)."), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, t!("Power on"), note, move || async move {
                    send_all(studio, &["M80".into()], SHORT_MS).await.map(|_| t!("Powered."))
                })>{t!("Power on (M80)")}</button>
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, t!("Power off"), note, move || async move {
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
        <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, t!("Releasing the motors"), note, move || async move {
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
                <button class="btn" id="verify-probe-deploy" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, t!("Deploying the probe"), probe_note, move || async move {
                    send_all(studio, &["M401".into()], SHORT_MS).await.map(|_| t!("Deployed: did the pin come out?"))
                })>{t!("Deploy (M401)")}</button>
                <button class="btn" id="verify-probe-stow" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| stow()>{t!("Stow (M402)")}</button>
            </div>
            {note_view(probe_note)}
        }))}
        {step(n(1), t!("Release the motors and watch the end-stops: the state of each one shows here, live."), view! {
            <div class="row-actions">
                {release_button(ctx, note)}
                <button class="btn btn-primary" id="verify-watch" prop:disabled=move || !studio.console.is_open() || ctx.stopped.get() title=move || studio.console.closed_reason().or_else(|| ctx.stopped.get().then(|| t!("Stopped (STOP): press Resume (M999) first."))) on:click=watch>
                    {move || if watching.get() { t!("Stop watching") } else { t!("Watch the end-stops (M119)") }}
                </button>
            </div>
            <div class="verify-chips">{chips}</div>
        })}
        {step(n(2), t!("Move every head away from its end-stop, then check: every end-stop must read open."), view! {
            <div class="row-actions">
                <button class="btn" id="verify-rest" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=check_rest>{t!("Check at rest")}</button>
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
            send_all(studio, &unleveled(studio, vec![format!("G92 {}", words.join(" "))]), SHORT_MS).await?;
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
                <button class="btn" id=format!("verify-move-{axis}") prop:disabled=move || !ctx.can_move() title=move || ctx.move_blocked() on:click=move |_| {
                    answers.update(|a| a[i] = None);
                    act(ctx, t!("Moving {axis} +{mm} mm", axis = axis.to_string(), mm = mm), note, move || async move {
                        let mut commands = jog(axis, mm, feed);
                        commands.push("M400".into());
                        send_all(studio, &unleveled(studio, commands), LONG_MS).await.map(|_| String::new())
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
                <button class="btn btn-primary" id="verify-set-middle" prop:disabled=move || !ctx.idle() || !ready.get() title=move || ctx.blocked().or_else(|| (!ready.get()).then(|| t!("Tick the box above first: every axis is about the middle."))) on:click=set_middle>{t!("Set the middle (G92)")}</button>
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
    // With more than one extruder, the one tested (`T<n>` before its commands: `M104` and `T:`
    // are the active one's)
    let extruders = extruders(studio);
    let extruder = RwSignal::new(0usize);
    let selected = move |commands: Vec<String>| match extruders > 1 {
        true => std::iter::once(format!("T{}", extruder.get_untracked())).chain(commands).collect(),
        false => commands,
    };
    let hot = move || temps(studio).hot_end;
    let warm = move || hot().is_some_and(|h| h.target > 0.0 && (h.current - h.target).abs() < 4.0);
    let heat = move |_| {
        let t = target.get_untracked().clamp(0.0, limits(studio).hot_end);
        ctx.heated.set_value(true);
        polling.set(true);
        act(ctx, t!("Heating the hot-end"), note, move || async move {
            send_all(studio, &powered(studio, selected(vec![format!("M104 S{}", gcode_number(t))])), SHORT_MS).await.map(|_| t!("Heating: wait for the temperature below."))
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
            let fed = send_all(studio, &powered(studio, selected(verify::extrude(mm, feed, volumetric))), LONG_MS).await;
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
            {(extruders > 1).then(|| view! {
                <div class="row-actions">
                    <label for="verify-extruder">{t!("Extruder")}</label>
                    <select id="verify-extruder" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:change=move |ev| {
                        if let Ok(n) = event_target_value(&ev).parse::<usize>() {
                            extruder.set(n);
                            // Its hot-end in `T:` from now on
                            ctx.quietly(vec![format!("T{n}")]);
                        }
                    }>
                        {(0..extruders).map(|n| view! { <option value=n.to_string() prop:selected=move || extruder.get() == n>{format!("T{n}")}</option> }).collect_view()}
                    </select>
                </div>
                <p class="small muted">{t!("Every extruder shares the direction and the steps per mm (M92 E) of the firmware: check each one, the others follow what you set.")}</p>
            })}
            <div class="row-actions">
                <input class="verify-number" type="number" name="verify-extrude-temperature" aria-label=t!("Hot-end temperature (\u{b0}C)") min="0" max=move || limits(studio).hot_end.to_string() prop:value=move || target.get().to_string() on:change=move |ev| target.set(event_target_value(&ev).parse().unwrap_or(200.0)) />
                <span class="small">"\u{b0}C"</span>
                <button class="btn btn-primary" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=heat>{t!("Heat (M104)")}</button>
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, t!("Turning the hot-end off"), note, move || async move {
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
                <button class="btn" prop:disabled=move || !ctx.idle() || !warm() title=move || ctx.blocked().or_else(|| (!warm()).then(cold)) on:click=move |_| extrude(10.0, 120.0)>{t!("Extrude 10 mm")}</button>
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
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| read_steps()>{t!("Read the current steps (M503)")}</button>
                <span class="small">{move || steps_now.get().map(|s| t!("Now: {steps} steps/mm", steps = fmt(s))).unwrap_or_default()}</span>
            </div>
            <div class="row-actions">
                <button class="btn btn-primary" prop:disabled=move || !ctx.idle() || !warm() title=move || ctx.blocked().or_else(|| (!warm()).then(cold)) on:click=move |_| extrude(100.0, 100.0)>{t!("Extrude 100 mm")}</button>
                <label class="small" for="verify-remaining">{t!("Left from the mark:")}</label>
                <input class="verify-number" type="number" id="verify-remaining" name="verify-remaining" step="0.1" prop:value=move || remaining.get().to_string() on:change=move |ev| remaining.set(event_target_value(&ev).parse().unwrap_or(20.0)) />
                <span class="small">"mm"</span>
            </div>
            {move || new_steps().map(|s| view! {
                <p class="small">{t!("Extruded {mm} mm: the new value is {steps} steps/mm.", mm = fmt(120.0 - remaining.get()), steps = fmt(s))}</p>
                <div class="row-actions">
                    <button class="btn btn-primary" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, t!("Applying"), note, move || async move {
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
    // Done: the hot-ends off, no more polling
    let on_done = move || {
        polling.set(false);
        ctx.quietly(verify::heaters_off(true, extruders, false, false));
    };
    section(ctx, "extrusion", 3, t!("Extrusion"), t!("The extruder pushes the filament the right way, and as much as asked."), body, on_done)
}

/// The position read (`M114`): X, Y, Z (and E)
type Position = RwSignal<[Option<f64>; 4]>;

/// Homes every axis (`G28`, the head then parked at the start of the X/Y travel) and reads the
/// position into `pos`. `unlevel`: the bed mesh off first (before the leveling)
fn home_all(ctx: Ctx, note: Note, pos: Position, unlevel: bool) {
    let studio = ctx.studio;
    act(ctx, t!("Homing"), note, move || async move {
        let commands = vec!["G28".into(), "M400".into()];
        let commands = if unlevel { unleveled(studio, commands) } else { powered(studio, commands) };
        send_all(studio, &commands, LONG_MS).await?;
        ctx.homed.set(true);
        ctx.middle.set(false);
        pos.set(position(studio).await?);
        Ok(t!("Homed."))
    })
}

/// The label of a jog button: `X −10`, `Z +0.1`
fn jog_label(axis: char, mm: f64) -> String {
    let sign = if mm < 0.0 { '\u{2212}' } else { '+' };
    format!("{axis} {sign}{}", gcode_number(mm.abs()))
}

/// The jog buttons of the axes of `axes` (X, Y, Z), a row per axis, from the most negative step to
/// the most positive: [JOG_STEPS] and the `fine` ones. `button(axis, mm, label)` makes each
fn jog_rows<V: IntoView>(axes: [bool; 3], fine: &[f64], button: impl Fn(char, f64, String) -> V) -> impl IntoView {
    let mut steps: Vec<f64> = JOG_STEPS.iter().chain(fine).copied().collect();
    steps.sort_by(f64::total_cmp);
    (0..3)
        .filter(|i| axes[*i])
        .map(|i| {
            let axis = XYZ[i];
            let buttons = steps.iter().map(|mm| button(axis, *mm, jog_label(axis, *mm))).collect_view();
            view! { <div class="row-actions jog-row">{buttons}</div> }
        })
        .collect_view()
}

/// A jog button (before the leveling: the bed mesh off): moves `axis` by `mm`, then reads the
/// position into `pos`
fn jog_button(ctx: Ctx, note: Note, pos: Position, axis: char, mm: f64, label: String) -> impl IntoView {
    let studio = ctx.studio;
    let feed = if axis == 'Z' { JOG_FEED_Z } else { JOG_FEED * 3.0 };
    view! {
        <button class="btn btn-small" prop:disabled=move || !ctx.can_move() title=move || ctx.move_blocked() on:click=move |_| act(ctx, t!("Moving"), note, move || async move {
            let mut commands = jog(axis, mm, feed);
            commands.push("M400".into());
            send_all(studio, &unleveled(studio, commands), LONG_MS).await?;
            pos.set(position(studio).await?);
            Ok(String::new())
        })>{label}</button>
    }
}

/// The position read, as `X.. Y.. Z..`
fn position_text(pos: Position) -> String {
    let p = pos.get();
    (0..3).filter_map(|i| p[i].map(|v| format!("{}{}", XYZ[i], fmt(v)))).collect::<Vec<_>>().join(" ")
}

#[component]
fn PositioningSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    let probe = has(studio, "with-probe");
    let pos: Position = RwSignal::new([None; 4]);
    let home = move |_| home_all(ctx, note, pos, true);
    // Probe repeatability: three G30 with the probe over the Z probe point
    let probe_note = RwSignal::new(None);
    let repeat = move |_| {
        act(ctx, t!("Probing 3 times"), probe_note, move || async move {
            let [x, y] = studio.with_resolved(|r| r.z_probe_point()).unwrap_or([0.0, 0.0]);
            let g30 = format!("G30 X{} Y{}", gcode_number(x), gcode_number(y));
            let mut zs = Vec::new();
            for _ in 0..3 {
                let lines = send_all(studio, &unleveled(studio, vec![g30.clone()]), LONG_MS).await?;
                zs.push(parse_probe_z(&lines).ok_or_else(|| t!("G30 reported no Z"))?);
            }
            let s = spread(&zs).unwrap_or(f64::NAN);
            let list = zs.iter().map(|z| fmt(*z)).collect::<Vec<_>>().join(", ");
            if s <= PROBE_REPEATABILITY {
                Ok(t!("Z {list}: spread {spread} mm, a good probe \u{2713}", list = list, spread = fmt(s)))
            } else {
                Err(t!("Z {list}: spread {spread} mm (more than 0.02): check the probe mount and its pin.", list = list, spread = fmt(s)))
            }
        })
    };
    // The corner: where X0 Y0 really is
    let corner_note = RwSignal::new(None);
    let to_corner = move |_| {
        act(ctx, t!("Going to X0 Y0"), corner_note, move || async move {
            send_all(studio, &unleveled(studio, vec!["G90".into(), "G1 Z5 F300".into(), "G1 X0 Y0 F3000".into(), "M400".into()]), LONG_MS).await?;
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
    let jog_btn = move |axis: char, mm: f64, label: String| jog_button(ctx, corner_note, pos, axis, mm, label);
    let axes = move || studio.with_resolved(|r| r.xyz()).unwrap_or([true; 3]);
    let homed = move || ctx.homed.get();
    let body = view! {
        {step("1", t!("Home every axis. Only after the end-stops and the directions are right: each axis must head towards its end-stop. One that heads away has its motor inverted (Directions), not its end-stop on the other side."), view! {
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-home" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=home>{t!("Home (G28)")}</button>
                <span class="small mono">{move || position_text(pos)}</span>
            </div>
        })}
        {probe.then(|| step("2", t!("The probe repeats itself: three probes at the same point must agree within 0.02 mm."), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() || !homed() title=move || ctx.home_blocked() on:click=repeat>{t!("Probe 3 times (G30)")}</button>
            </div>
            {note_view(probe_note)}
        }))}
        {step(if probe { "3" } else { "2" }, t!("The origin: the nozzle at X0 Y0 must be right over the G-code origin (the front left corner of the bed, as the slicers expect). Move it there with the buttons; the offset to origin follows."), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() || !homed() title=move || ctx.home_blocked() on:click=to_corner>{t!("Go to X0 Y0")}</button>
                <span class="small mono">{move || position_text(pos)}</span>
            </div>
            {move || jog_rows(axes(), &[], jog_btn)}
            <div class="row-actions">
                <button class="btn btn-primary" prop:disabled=move || !ctx.idle() || !homed() title=move || ctx.home_blocked() on:click=corner_here>{t!("It is over the corner")}</button>
            </div>
            {note_view(corner_note)}
        })}
        {note_view(note)}
        <p class="small muted">{t!("The tool to probe offset in X and Y: measure it with a ruler (from the nozzle to the probe pin) and set it in the parameters (Tool to probe offset).")}</p>
    };
    section(ctx, "positioning", 4, t!("Positioning"), t!("The homing, the probe and the origin: X0 Y0 is the corner of the bed."), body, || {})
}

/// The leveling: Z0 at the bed (paper test), with `with-mesh-leveling` the bed mesh (probed with
/// `G29`, shown, applied with `M420` and saved), with a probe the tramming corners measured
/// (`G30`), and the bed trammed by its screws last
#[component]
fn LevelingSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    let probe = has(studio, "with-probe");
    let with_mesh = has(studio, "with-mesh-leveling");
    let pos: Position = RwSignal::new([None; 4]);
    let homed = move || ctx.homed.get();
    let home_note = RwSignal::new(None);
    let home = move |_| home_all(ctx, home_note, pos, true);
    // Paper test: Z where the nozzle touches. Its own position (read after each button) and the
    // probe Z offset of the board (`M851`), shown as they change
    let paper_note = RwSignal::new(None);
    let paper_pos: Position = RwSignal::new([None; 4]);
    let board_z_offset = RwSignal::new(None::<f64>);
    let probe_point = move || studio.with_resolved(|r| r.z_probe_point()).unwrap_or([0.0, 0.0]);
    // Over the probe point at `z`, below Z0 allowed for the test (`M211 S0`: the soft end-stops
    // back on when the paper drags, or before the corners and the tramming)
    let over_probe_point = move |z: f64| {
        let [x, y] = probe_point();
        vec![
            "G90".into(),
            "G1 Z5 F300".into(),
            format!("G1 X{} Y{} F3000", gcode_number(x), gcode_number(y)),
            format!("G1 Z{} F300", gcode_number(z)),
            "M400".into(),
            "M211 S0".into(),
        ]
    };
    let to_probe_point = move |_| {
        act(ctx, t!("Going to the probe point"), paper_note, move || async move {
            send_all(studio, &unleveled(studio, over_probe_point(1.0)), LONG_MS).await?;
            paper_pos.set(position(studio).await?);
            if probe {
                board_z_offset.set(board_probe_offset(studio).await?.and_then(|o| o[2]));
            }
            Ok(t!("Slide a sheet of paper under the nozzle and lower it until the paper drags a little."))
        })
    };
    let touched = move |_| {
        let label = if probe { t!("Applying the offset and homing again") } else { t!("Reading Z") };
        act(ctx, label, paper_note, move || async move {
            let p = position(studio).await?;
            let z = p[2].ok_or_else(|| t!("M114 reported no Z"))?;
            send_all(studio, &["G1 Z5 F300".into(), "M400".into(), "M211 S1".into()], LONG_MS).await?;
            if probe {
                // From the offset of the board, not the configuration's (its EEPROM may hold another)
                let old = match board_probe_offset(studio).await?.and_then(|o| o[2]) {
                    Some(z) => z,
                    None => axis_value(studio, "DEFAULT_PROBE_OFFSET_FU", "z").unwrap_or(0.0),
                };
                let new = probe_z_after_paper(old, z);
                send_all(studio, &[format!("M851 Z{}", gcode_number(new)), "M500".into()], SHORT_MS).await?;
                set_axis(ctx, "DEFAULT_PROBE_OFFSET_FU", "z", new);
                board_z_offset.set(Some(new));
                // Z0 comes from the homing: until the next one, every probing (G29, G30) would be
                // off by the change. Homed again, then over the probe point at Z0 to check it
                let mut commands = vec!["G28".to_string(), "M400".to_string()];
                commands.extend(over_probe_point(0.0));
                send_all(studio, &unleveled(studio, commands), LONG_MS).await?;
                ctx.homed.set(true);
                ctx.middle.set(false);
                paper_pos.set(position(studio).await?);
                Ok(t!("The nozzle touched at Z {z}: probe Z offset {old} \u{2192} {new} mm, applied, saved (M851, M500) and set in the configuration. Homed again with it, the nozzle is now at Z 0 over the probe point: the paper must drag the same. If it does not, adjust and press again.", z = fmt(z), old = fmt(old), new = fmt(new)))
            } else {
                let layout = layout(studio).ok_or_else(|| t!("No geometry"))?;
                set_layout(ctx, shift_origin(&layout, 2, z));
                Ok(t!("The nozzle touched at Z {z}: the Z homing point moved by {z} mm in the configuration (build and flash to use it).", z = fmt(z)))
            }
        })
    };
    // What the paper test reads now: where the nozzle is and what it would set
    let paper_live = move || {
        let z = paper_pos.get()[2]?;
        let offset = match (probe, board_z_offset.get()) {
            (true, Some(now)) => t!("Probe Z offset on the board (M851): {now} mm. If the paper drags here, the bed is at Z {z} and the offset becomes {new} mm.", now = fmt(now), z = fmt(z), new = fmt(probe_z_after_paper(now, z))),
            (true, None) => t!("If the paper drags here, the bed is at Z {z}: the probe Z offset moves by {z} mm.", z = fmt(z)),
            (false, _) => t!("If the paper drags here, the bed is at Z {z}: the Z homing point moves by {z} mm.", z = fmt(z)),
        };
        Some(view! {
            <p class="small mono" id="verify-paper-position">{t!("Nozzle (M114): {position}", position = position_text(paper_pos))}</p>
            <p class="small" id="verify-paper-offset">{offset}</p>
        })
    };
    let jog_btn = move |axis: char, mm: f64, label: String| jog_button(ctx, paper_note, paper_pos, axis, mm, label);
    let (corners_n, tram_n) = match (with_mesh, probe) {
        (true, _) => ("6", "7"),
        (false, true) => ("3", "4"),
        (false, false) => ("", "3"),
    };
    let screws = bed_screws(studio);
    let tram_note = RwSignal::new(None);
    // Where the paper drags at each tramming corner (Z, and whether the mesh was applied), the
    // corner the nozzle is at and its position
    let tram_z = RwSignal::new([None::<(f64, bool)>; 4]);
    let at_corner = RwSignal::new(None::<usize>);
    let tram_pos: Position = RwSignal::new([None; 4]);
    // A homing (or its loss) moves the nozzle off the corner
    Effect::new(move |_| {
        ctx.homed.track();
        at_corner.set(None);
    });
    // The tramming with the bed mesh applied (what is left after its correction) or not (the bed
    // itself)
    let tram_mesh = RwSignal::new(true);
    // The corners measured by the probe (G30): the bed there and the mesh, what it leaves
    let tram_probed = RwSignal::new(Vec::<CornerReading>::new());
    let tram_probed_mesh = RwSignal::new(false);
    let probe_corners_run = move |_| {
        act(ctx, t!("Probing the corners"), tram_note, move || async move {
            let layout = layout(studio).ok_or_else(|| t!("No geometry"))?;
            let offset = probe_xy_offset(studio).await?;
            let points = verify::probe_corners(&layout, TRAMMING_INSET, offset);
            at_corner.set(None);
            tram_probed.set(Vec::new());
            let (out, report) = probe_bed_at(studio, &points, with_mesh, |r| tram_probed.set(r.to_vec())).await?;
            tram_probed_mesh.set(report.as_ref().is_some_and(|m| !m.grid.is_empty()));
            tram_probed.set(out.clone());
            tram_pos.set(position(studio).await?);
            let off_corner = out.iter().zip(tramming_corners(&layout, TRAMMING_INSET)).any(|(r, c)| (r.at[0] - c[0]).abs() > 0.05 || (r.at[1] - c[1]).abs() > 0.05);
            Ok(match off_corner {
                true => t!("The probe measured the four corners (G30); where it does not reach a corner it measured the nearest point it reaches (\u{2020})."),
                false => t!("The probe measured the four corners (G30)."),
            })
        })
    };
    let corner_go = move |n: usize| {
        view! {
            <button class="btn btn-small" prop:disabled=move || !ctx.can_move() || !ctx.homed.get() title=move || ctx.home_blocked() on:click=move |_| act(ctx, t!("Going to a corner"), tram_note, move || async move {
                let layout = layout(studio).ok_or_else(|| t!("No geometry"))?;
                let c = tramming_corners(&layout, TRAMMING_INSET)[n];
                // The soft end-stops back on (the paper test turns them off)
                let mut commands = vec!["M211 S1".to_string()];
                if with_mesh {
                    commands.push(if tram_mesh.get_untracked() { verify::MESH_ON } else { verify::MESH_OFF }.to_string());
                }
                // Below Z0 allowed there (`M211 S0`), as in the paper test: the paper may drag lower
                commands.extend(["G90".into(), "G1 Z5 F300".into(), format!("G1 X{} Y{} F3000", gcode_number(c[0]), gcode_number(c[1])), "G1 Z0 F300".into(), "M400".into(), "M211 S0".into()]);
                at_corner.set(None);
                send_all(studio, &powered(studio, commands), LONG_MS).await.map_err(|e| match e.contains(verify::MESH_ON) {
                    true => t!("No bed mesh to apply: probe it first (G29), or tram without it. {error}", error = e),
                    false => e,
                })?;
                at_corner.set(Some(n));
                tram_pos.set(position(studio).await?);
                let n = n + 1;
                Ok(match (with_mesh && tram_mesh.get_untracked(), probe) {
                    (true, _) => t!("At corner {n}, Z0 with the mesh applied: lower or raise the nozzle until the paper drags a little and press \u{201c}The paper drags here\u{201d}. Nothing to turn.", n = n),
                    (false, _) => t!("At corner {n}, Z0: lower or raise the nozzle until the paper drags a little and press \u{201c}The paper drags here\u{201d}.", n = n),
                })
            })>{format!("{}", n + 1)}</button>
        }
    };
    // Z jogs at the corner, the mesh kept as it is (applied or not)
    let tram_jog = move |axis: char, mm: f64, label: String| {
        view! {
            <button class="btn btn-small" prop:disabled=move || !ctx.can_move() || at_corner.get().is_none() title=move || ctx.move_blocked().or_else(|| at_corner.get().is_none().then(not_at_corner)) on:click=move |_| act(ctx, t!("Moving"), tram_note, move || async move {
                let mut commands = jog(axis, mm, JOG_FEED_Z);
                commands.push("M400".into());
                send_all(studio, &powered(studio, commands), LONG_MS).await?;
                tram_pos.set(position(studio).await?);
                Ok(String::new())
            })>{label}</button>
        }
    };
    // The Z where the paper drags at the corner the nozzle is at
    let paper_drags = move |_| {
        act(ctx, t!("Reading Z"), tram_note, move || async move {
            let n = at_corner.get_untracked().ok_or_else(|| t!("Go to a corner first"))?;
            let p = position(studio).await?;
            let z = p[2].ok_or_else(|| t!("M114 reported no Z"))?;
            tram_pos.set(p);
            let meshed = with_mesh && tram_mesh.get_untracked();
            tram_z.update(|t| t[n] = Some((z, meshed)));
            Ok(t!("Corner {n}: the paper drags at Z {z}.", n = n + 1, z = format!("{z:+.2}")))
        })
    };
    // The corners measured with the paper: where it drags at each one and what it tells
    let tram_table = move || {
        let measured = tram_z.get();
        let probed = tram_probed.get();
        if measured.iter().all(Option::is_none) && probed.is_empty() {
            return None;
        }
        let corners = layout(studio).map(|l| tramming_corners(&l, TRAMMING_INSET)).unwrap_or_default();
        let by_probe = !probed.is_empty();
        let probe_mesh = by_probe && tram_probed_mesh.get();
        let signed = |v: f64| format!("{v:+.3}");
        let high = |v: f64| if v.abs() > TRAMMING_TOLERANCE { "verify-mesh-high" } else { "" };
        // Probed elsewhere than the corner: the nearest point the probe reaches
        let elsewhere = |r: &CornerReading, c: [f64; 2]| (r.at[0] - c[0]).abs() > 0.05 || (r.at[1] - c[1]).abs() > 0.05;
        let rows = measured
            .iter()
            .enumerate()
            .map(|(i, m)| {
                let (z, mode) = match m {
                    Some((z, true)) => (format!("{z:+.2}"), t!("applied")),
                    Some((z, false)) => (format!("{z:+.2}"), t!("off")),
                    None => (String::new(), String::new()),
                };
                let class = if m.is_some_and(|(z, _)| z.abs() > TRAMMING_TOLERANCE) { "verify-mesh-high" } else { "" };
                let reading = probed.get(i).copied();
                let off = reading.is_some_and(|r| elsewhere(&r, corners[i]));
                let at = reading.map(|r| format!("X{} Y{}", fmt(r.at[0]), fmt(r.at[1]))).unwrap_or_default();
                view! {
                    <tr>
                        <th>{screw_label(studio, i, corners[i])}</th>
                        <td class=class>{z}</td>
                        {with_mesh.then(|| view! { <td>{mode}</td> })}
                        {by_probe.then(|| view! {
                            <td title=at>{reading.map(|r| signed(r.bed)).unwrap_or_default()}{off.then_some(" \u{2020}")}</td>
                        })}
                        {probe_mesh.then(|| view! {
                            <td>{reading.and_then(|r| r.mesh).map(signed).unwrap_or_default()}</td>
                            <td class=reading.map(|r| high(r.left(true))).unwrap_or("")>{reading.map(|r| signed(r.left(true))).unwrap_or_default()}</td>
                        })}
                    </tr>
                }
            })
            .collect_view();
        // The probe: the real height of the bed at the corners, what the mesh compensates there
        // and what it leaves
        let probe_summary = (probed.len() == 4).then(|| {
            let beds: Vec<f64> = probed.iter().map(|r| r.bed).collect();
            let lefts: Vec<f64> = probed.iter().map(|r| r.left(true)).collect();
            let worst = |v: &[f64]| v.iter().fold(0.0f64, |m, v| m.max(v.abs()));
            let off = probed.iter().zip(corners).any(|(r, c)| elsewhere(r, c));
            view! {
                <p class="small" id="verify-tram-probe-summary">
                    {match probe_mesh {
                        true => t!("The probe: the bed {spread} mm between the corners, at most {worst} mm off Z0; the mesh compensates it there and leaves {left} mm between them, at most {left_worst} mm off Z0.", spread = fmt(spread(&beds).unwrap_or(0.0)), worst = fmt(worst(&beds)), left = fmt(spread(&lefts).unwrap_or(0.0)), left_worst = fmt(worst(&lefts))),
                        false => t!("The probe: the bed {spread} mm between the corners, at most {worst} mm off Z0 (no mesh compensates it).", spread = fmt(spread(&beds).unwrap_or(0.0)), worst = fmt(worst(&beds))),
                    }}
                </p>
                {off.then(|| view! { <p class="small muted">{t!("\u{2020} Out of the reach of the probe: measured at the nearest point it reaches (in the tooltip).")}</p> })}
            }
        });
        // Every corner measured the same way: its verdict
        let all: Option<Vec<(f64, bool)>> = measured.iter().copied().collect();
        let meshed = all.as_ref().filter(|a| a.iter().all(|(_, m)| *m)).map(|a| a.iter().map(|(z, _)| *z).collect::<Vec<f64>>());
        let bare = all.as_ref().filter(|a| a.iter().all(|(_, m)| !*m)).map(|a| a.iter().map(|(z, _)| *z).collect::<Vec<f64>>());
        let verdict = meshed.and_then(|z| mesh_check(&z)).map(|check| match check {
            MeshCheck::Matches => ("small ok", t!("With the mesh applied the paper drags at Z0 at every corner: the mesh matches the bed. Nothing to turn.")),
            MeshCheck::ZOffset(m) => ("small warn-text", t!("Every corner off alike, {mm} mm: the Z offset, not the mesh. Redo the paper test (step 2), then probe the mesh again.", mm = format!("{m:+.2}"))),
            MeshCheck::Corners(list) => {
                let list = list.iter().map(|i| bed_side(studio, corners[*i])).collect::<Vec<_>>().join(", ");
                ("small field-error", t!("The mesh does not match the bed at: {corners}. Below zero the nozzle stays high there (the paper loose at Z0), above zero it presses. If a knob was turned after the mesh was probed, probe it again (step 3). If not, compare with the probe by the screws (step {step}): where the probe reads the bed as the mesh holds it but the paper does not agree, the probe and the nozzle disagree there (the carriage tilts along the axis, or the probe mount bends): mechanical, a mesh cannot see it.", corners = list, step = corners_n))
            }
        });
        // Without the mesh: the bed at each corner, the knobs to turn
        let plan = bare.and_then(|z| {
            let readings: Vec<CornerReading> = corners.iter().zip(z).map(|(c, z)| CornerReading { at: *c, bed: z, mesh: None }).collect();
            screws.with(|s| tramming_plan(&readings, s, &screw_positions(studio, screws)).map(|p| (p, s.pitch)))
        });
        Some(view! {
            <div class="verify-dyn-wrap">
                <table class="verify-table verify-dyn-table verify-mesh" id="verify-tram-corners">
                    <thead><tr>
                        <th>{t!("Corner")}</th>
                        <th>{t!("The paper drags at Z")}</th>
                        {with_mesh.then(|| view! { <th>{t!("Mesh")}</th> })}
                        {by_probe.then(|| view! { <th>{t!("Bed (G30)")}</th> })}
                        {probe_mesh.then(|| view! { <th>{t!("Mesh there")}</th><th>{t!("With the mesh")}</th> })}
                    </tr></thead>
                    <tbody>{rows}</tbody>
                </table>
            </div>
            {probe_summary}
            {verdict.map(|(class, text)| view! { <p class=class id="verify-tram-verdict">{text}</p> })}
            {plan.map(|(p, pitch)| view! {
                <p class="small">{match p.level() {
                    true => t!("Every screw within {tol} mm of the reference: the bed is trammed.", tol = fmt(TRAMMING_TOLERANCE)),
                    false => t!("Turn each knob as the table says, then measure again: turning one moves the bed a little at the others, two or three rounds. Seen from above; a full turn moves the bed {pitch} mm.", pitch = fmt(pitch)),
                }}</p>
                {plan_table(studio, &p)}
            })}
        })
    };
    let body = view! {
        {step("1", t!("Home every axis first: these steps need the position known."), view! {
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-level-home" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=home>{t!("Home (G28)")}</button>
                <span class="small mono">{move || position_text(pos)}</span>
            </div>
            {note_view(home_note)}
        })}
        {step("2", if probe {
            t!("Z offset (paper test): at the probe point, lower the nozzle until a sheet of paper drags a little under it. The probe offset follows, and the machine homes again with it.")
        } else {
            t!("Z zero (paper test): lower the nozzle until a sheet of paper drags a little under it. The Z homing point follows.")
        }, view! {
            <div class="row-actions">
                <button class="btn" id="verify-paper-go" prop:disabled=move || !ctx.idle() || !homed() title=move || ctx.home_blocked() on:click=to_probe_point>{t!("Go there (Z 1)")}</button>
            </div>
            {jog_rows([false, false, true], &JOG_PAPER_STEPS, jog_btn)}
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-paper-drags" prop:disabled=move || !ctx.idle() || !homed() title=move || ctx.home_blocked() on:click=touched>{t!("The paper drags now")}</button>
            </div>
            {paper_live}
            {note_view(paper_note)}
        })}
        {with_mesh.then(|| view! { <MeshSteps ctx=ctx note=note /> })}
        {probe.then(|| view! { <CornerProbeStep ctx=ctx n=corners_n screws=screws /> })}
        {step(tram_n, match (with_mesh, probe) {
            (true, _) => t!("Bed tramming, checked with the paper: at each corner lower the nozzle until the paper drags a little, as at the probe point, and press \u{201c}The paper drags here\u{201d}. With the mesh applied (the switch on) nothing is turned: the paper must drag at Z0 at every corner, and the table tells why where it does not. Without it, the bed itself: the table tells which knob to turn and how much (as the probing by the screws, step {step}).", step = corners_n),
            (false, true) => t!("Bed tramming, checked with the paper: at each corner lower the nozzle until the paper drags a little, as at the probe point, and press \u{201c}The paper drags here\u{201d}: the table tells which knob to turn and how much (as the probing by the screws, step {step}).", step = corners_n),
            (false, false) => t!("Bed tramming: at each corner lower the nozzle until the paper drags a little, as at Z0 in the paper test, and press \u{201c}The paper drags here\u{201d}: the table tells which knob to turn and how much."),
        }, view! {
            {with_mesh.then(|| view! {
                <label class="switch-label small">
                    <input type="checkbox" id="verify-tram-mesh" prop:checked=move || tram_mesh.get() on:change=move |ev| tram_mesh.set(event_target_checked(&ev)) />
                    {t!("Bed mesh applied (M420 S1)")}
                </label>
            })}
            <div class="row-actions">
                <span class="small">{t!("Corner")}</span>
                {corner_go(0)}{corner_go(1)}{corner_go(2)}{corner_go(3)}
                {probe.then(|| view! {
                    <button class="btn btn-small" id="verify-tram-probe" title=move || tip(&t!("The probe measures the bed at the four corners: its real height there and, with a bed mesh, what the mesh compensates and what it leaves"), ctx.home_blocked()) prop:disabled=move || !ctx.idle() || !ctx.homed.get() on:click=probe_corners_run>{t!("Probe the corners (G30)")}</button>
                })}
                <button class="btn btn-small" id="verify-tram-lift" title=move || tip(&t!("The tool presses the bed too hard: move it 10 mm up before turning the knob"), ctx.move_blocked()) prop:disabled=move || !ctx.can_move() on:click=move |_| act(ctx, t!("Raising Z"), tram_note, move || async move {
                    let mut commands = jog('Z', 10.0, JOG_FEED_Z);
                    commands.push("M400".into());
                    send_all(studio, &powered(studio, commands), LONG_MS).await?;
                    pos.set(position(studio).await?);
                    Ok(t!("Z raised 10 mm."))
                })>{t!("Raise Z 10 mm")}</button>
            </div>
            {jog_rows([false, false, true], &JOG_PAPER_STEPS, tram_jog)}
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-tram-drags" prop:disabled=move || !ctx.idle() || at_corner.get().is_none() title=move || ctx.blocked().or_else(|| at_corner.get().is_none().then(not_at_corner)) on:click=paper_drags>{t!("The paper drags here")}</button>
                <span class="small mono">{move || position_text(tram_pos)}</span>
            </div>
            {tram_table}
            {(!probe).then(|| screw_settings(ctx, screws, false))}
            {note_view(tram_note)}
        })}
        {note_view(note)}
    };
    let (title, intro) = match with_mesh {
        true => (
            t!("Leveling and bed mesh"),
            t!("Z0 at the bed (paper test), the bed mesh (the probe measures the bed on a grid of points and every move follows it) and the bed trammed by its screws, with the mesh applied or not: the first layer at the same height everywhere."),
        ),
        false => (t!("Leveling"), t!("Z0 at the bed (paper test) and the bed trammed by its screws: the first layer at the same height everywhere.")),
    };
    section(ctx, "leveling", 5, title, intro, body, || {})
}

/// The leveling screws of the machine (kept by machine, see [storage::load_bed_screws]): the
/// thread, the way the knobs turn and where they are
fn bed_screws(studio: Studio) -> RwSignal<BedScrews> {
    let machine = StoredValue::new(machine_key(studio));
    let screws = RwSignal::new(storage::load_bed_screws(&machine.get_value()));
    Effect::new(move |_| screws.with(|s| storage::store_bed_screws(&machine.get_value(), s)));
    screws
}

/// Where the leveling screws are: the ones given, else the tramming corners
fn screw_positions(studio: Studio, screws: RwSignal<BedScrews>) -> Vec<[f64; 2]> {
    layout(studio).map(|l| screws.with(|s| s.positions(&l))).unwrap_or_default()
}

/// The side of the bed of a point (its center: the world center), as seen from the front (X0 Y0
/// at the front left, as Marlin)
fn bed_side(studio: Studio, at: [f64; 2]) -> String {
    let center = layout(studio).map(|l| l.world_center).unwrap_or([0.0; 3]);
    match (at[1] < center[1], at[0] < center[0]) {
        (true, true) => t!("front left"),
        (true, false) => t!("front right"),
        (false, false) => t!("back right"),
        (false, true) => t!("back left"),
    }
}

/// `1 front left (X30 Y30)`
fn screw_label(studio: Studio, i: usize, at: [f64; 2]) -> String {
    format!("{} {} (X{} Y{})", i + 1, bed_side(studio, at), fmt(at[0]), fmt(at[1]))
}

/// What to do with a knob: which way, how much (turns, degrees) and what it does to the bed, and
/// the class of its cell
fn turn_text(s: &ScrewTurn, reference: bool) -> (&'static str, String) {
    if reference {
        return ("ok", t!("reference: leave it as it is"));
    }
    if s.level() {
        return ("ok", "\u{2713}".to_string());
    }
    // Coloured as the bed there: low (to go up) or high
    let class = if s.change > 0.0 { "verify-mesh-low" } else { "verify-mesh-high" };
    let way = if s.turns > 0.0 { t!("\u{21bb} clockwise") } else { t!("\u{21ba} counter-clockwise") };
    let degrees = ((s.turns.abs() * 360.0 / 5.0).round() * 5.0) as i64;
    let bed = if s.change > 0.0 { t!("the bed up {mm} mm", mm = fmt(s.change)) } else { t!("the bed down {mm} mm", mm = fmt(-s.change)) };
    (class, t!("{way} {turns} turn ({degrees}\u{b0}): {bed}", way = way, turns = format!("{:.2}", s.turns.abs()), degrees = degrees, bed = bed))
}

/// The screws of a [TrammingPlan], one row each: which, and what to do with its knob
fn plan_table(studio: Studio, plan: &TrammingPlan) -> impl IntoView + use<> {
    let rows = plan
        .screws
        .iter()
        .enumerate()
        .map(|(i, s)| {
            let (class, action) = turn_text(s, plan.reference == i);
            // No "-0.000" for what rounds to zero
            let height = if s.height.abs() < 0.0005 { 0.0 } else { s.height };
            view! { <tr><th>{screw_label(studio, i, s.at)}</th><td>{format!("{height:+.3}")}</td><td class=class>{action}</td></tr> }
        })
        .collect_view();
    view! {
        <div class="verify-dyn-wrap">
            <table class="verify-table verify-dyn-table verify-mesh" id="verify-paper-screws">
                <thead><tr><th>{t!("Screw")}</th><th>{t!("Bed")}</th><th>{t!("Knob")}</th></tr></thead>
                <tbody>{rows}</tbody>
            </table>
        </div>
    }
}

/// The thread of the leveling screws, the way their knobs turn and where they are
fn screw_settings(ctx: Ctx, screws: RwSignal<BedScrews>, probe: bool) -> impl IntoView {
    let studio = ctx.studio;
    let positions = move || screw_positions(studio, screws);
        let pitch = move || screws.with(|s| s.pitch);
        let raises = move || screws.with(|s| s.clockwise_raises);
        let count = positions().len();
        view! {
            <div class="row-actions">
                <label for="verify-screw-thread" class="small">{t!("Screws")}</label>
                <select id="verify-screw-thread" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:change=move |ev| {
                    if let Ok(p) = event_target_value(&ev).parse::<f64>() {
                        screws.update(|s| s.pitch = p);
                    }
                }>
                    {SCREW_PITCHES.iter().map(|(thread, p)| view! {
                        <option value=p.to_string() prop:selected=move || (pitch() - p).abs() < 1e-9>{t!("{thread} ({pitch} mm per turn)", thread = *thread, pitch = fmt(*p))}</option>
                    }).collect_view()}
                </select>
                <select id="verify-screw-way" aria-label=t!("Which way the screws turn") prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:change=move |ev| {
                    let raises = event_target_value(&ev) == "raises";
                    screws.update(|s| s.clockwise_raises = raises);
                }>
                    <option value="raises" prop:selected=raises>{t!("Clockwise from above raises the bed")}</option>
                    <option value="lowers" prop:selected=move || !raises()>{t!("Clockwise from above lowers the bed")}</option>
                </select>
            </div>
            <details class="small">
                <summary>{t!("Where the screws are (X, Y)")}</summary>
                <div class="row-actions">
                    {(0..count).map(|i| {
                        let set = move |k: usize, v: f64| {
                            let current = positions();
                            screws.update(|s| {
                                let mut list = current.clone();
                                if let Some(point) = list.get_mut(i) {
                                    point[k] = v;
                                }
                                s.at = Some(list);
                            });
                        };
                        let coord = move |k: usize| positions().get(i).map(|p| fmt(p[k])).unwrap_or_default();
                        view! {
                            <span class="small">{move || positions().get(i).map(|p| format!("{} {}", i + 1, bed_side(studio, *p))).unwrap_or_default()}</span>
                            <input class="verify-number" type="number" name=format!("verify-screw-{i}-x") aria-label=t!("Screw {n}, {axis} (mm)", n = i + 1, axis = "X") step="0.1" prop:value=move || coord(0) on:change=move |ev| if let Ok(v) = event_target_value(&ev).parse() { set(0, v) } />
                            <input class="verify-number" type="number" name=format!("verify-screw-{i}-y") aria-label=t!("Screw {n}, {axis} (mm)", n = i + 1, axis = "Y") step="0.1" prop:value=move || coord(1) on:change=move |ev| if let Ok(v) = event_target_value(&ev).parse() { set(1, v) } />
                        }
                    }).collect_view()}
                    <button class="btn btn-small" prop:disabled=move || screws.with(|s| s.at.is_none()) title=move || screws.with(|s| s.at.is_none()).then(|| t!("The screws are at the tramming corners already.")) on:click=move |_| screws.update(|s| s.at = None)>{t!("At the tramming corners")}</button>
                </div>
                <p class="small muted">{match probe {
                    true => t!("The probe measures as near each screw as it reaches, and the height of the bed at the screw follows from the four points. The tramming corners by default."),
                    false => t!("The height of the bed at each screw follows from the four corners measured with the paper. The tramming corners by default."),
                }}</p>
            </details>
        }
}

/// The tool to probe offset X and Y the board uses (`M851`), else the one of the configuration:
/// where `G30 X Y` puts the nozzle for the probe to be there
async fn probe_xy_offset(studio: Studio) -> Result<[f64; 2], String> {
    let offset = board_probe_offset(studio).await?.unwrap_or_default();
    let config = |axis: &str| axis_value(studio, "DEFAULT_PROBE_OFFSET_FU", axis).unwrap_or(0.0);
    Ok([offset[0].unwrap_or_else(|| config("x")), offset[1].unwrap_or_else(|| config("y"))])
}

/// Probes the bed at each point (`G30 X Y`, the probe there, the soft end-stops on) and reads the
/// bed mesh there (`M420 V`, `with_mesh`): the readings, as each one comes (`progress`), and the
/// mesh report
async fn probe_bed_at(
    studio: Studio,
    points: &[[f64; 2]],
    with_mesh: bool,
    progress: impl Fn(&[CornerReading]),
) -> Result<(Vec<CornerReading>, Option<MeshReport>), String> {
    send_all(studio, &powered(studio, vec!["M211 S1".into(), "G90".into()]), SHORT_MS).await?;
    let mut out = Vec::new();
    for p in points {
        let lines = send_all(studio, &[format!("G30 X{} Y{}", gcode_number(p[0]), gcode_number(p[1]))], LONG_MS).await?;
        let [x, y, z] = parse_probe(&lines).ok_or_else(|| t!("G30 reported no Z"))?;
        out.push(CornerReading { at: [x, y], bed: z, mesh: None });
        progress(&out);
    }
    let mut report = None;
    if with_mesh {
        let mesh = parse_mesh(&send_all(studio, &["M420 V".into()], SHORT_MS).await?);
        for r in out.iter_mut() {
            r.mesh = mesh.height(r.at[0], r.at[1]);
        }
        report = Some(mesh);
    }
    Ok((out, report))
}

/// The leveling screws of the bed, the bed measured by the probe by each one (`G30`), before the
/// tramming: the height of the bed at each screw above the bed plane of the homing (where the paper
/// test set Z0) and which way to turn its knob and how much, to bring it as high as the reference
/// screw (left as it is). With a bed mesh, also its correction there and what is left at Z0 with it
/// applied. The probe measures the bed itself (printhor turns the mesh off while it probes): the
/// correction is the mesh's at that point (`M420 V`). The thread of the screws, the way the knobs
/// turn and where the screws are (the tramming corners unless given) are kept by machine; a second
/// measurement tells when the knobs moved the bed the other way
#[component]
fn CornerProbeStep(ctx: Ctx, n: &'static str, screws: RwSignal<BedScrews>) -> impl IntoView {
    let studio = ctx.studio;
    let with_mesh = has(studio, "with-mesh-leveling");
    let note = RwSignal::new(None);
    let readings = RwSignal::new(Vec::<CornerReading>::new());
    let mesh = RwSignal::new(None::<MeshReport>);
    let positions = move || screw_positions(studio, screws);
    let plan = Memo::new(move |_| tramming_plan(&readings.get(), &screws.get(), &positions()));
    // The bed moved the other way than the last plan asked at the screws turned since: the way of
    // the knobs switched
    let switched = RwSignal::new(false);
    // The bed at the probe point (Z0) before and after the screws: drift, steps lost in Z or a
    // probe that does not repeat itself
    let zero = RwSignal::new(None::<(f64, Option<f64>)>);
    let run = move |_| {
        act(ctx, t!("Probing by the screws"), note, move || async move {
            let layout = layout(studio).ok_or_else(|| t!("No geometry"))?;
            let probe = probe_xy_offset(studio).await?;
            // The plan just followed, to compare the next one with (the same screws)
            let at = positions();
            let before = plan.get_untracked().filter(|p| p.screws.iter().map(|s| s.at).eq(at.iter().copied()));
            switched.set(false);
            readings.set(Vec::new());
            mesh.set(None);
            zero.set(None);
            // The soft end-stops back on (the paper test turns them off)
            send_all(studio, &powered(studio, vec!["M211 S1".into(), "G90".into()]), SHORT_MS).await?;
            let center = studio.with_resolved(|r| r.z_probe_point()).unwrap_or([0.0, 0.0]);
            let at_center = format!("G30 X{} Y{}", gcode_number(center[0]), gcode_number(center[1]));
            let first = parse_probe(&send_all(studio, std::slice::from_ref(&at_center), LONG_MS).await?).ok_or_else(|| t!("G30 reported no Z"))?[2];
            zero.set(Some((first, None)));
            let (out, report) = probe_bed_at(studio, &probe_points(&layout, &at, probe), with_mesh, |r| readings.set(r.to_vec())).await?;
            readings.set(out.clone());
            mesh.set(report);
            let last = parse_probe(&send_all(studio, &[at_center], LONG_MS).await?).ok_or_else(|| t!("G30 reported no Z"))?[2];
            zero.set(Some((first, Some(last))));
            let now = tramming_plan(&out, &screws.get_untracked(), &at);
            if let (Some(before), Some(now)) = (before, now)
                && turned_the_other_way(&before, &now) == Some(true)
            {
                screws.update(|s| s.clockwise_raises = !s.clockwise_raises);
                switched.set(true);
            }
            Ok(String::new())
        })
    };
    let table = move || {
        let rows = readings.get();
        if rows.is_empty() {
            return None;
        }
        let report = mesh.get();
        let has_mesh = report.as_ref().is_some_and(|m| !m.grid.is_empty());
        let signed = |v: f64| format!("{v:+.3}");
        let plan = plan.get();
        let lefts: Vec<f64> = rows.iter().map(|r| r.left(true)).collect();
        let outside = report.as_ref().is_some_and(|m| has_mesh && rows.iter().any(|r| !m.covers(r.at[0], r.at[1])));
        let mesh_off = report.as_ref().is_some_and(|m| has_mesh && !m.enabled);
        let left_too_much = has_mesh && lefts.iter().any(|v| v.abs() > TRAMMING_TOLERANCE);
        let complete = rows.len() == positions().len();
        Some(view! {
            <div class="verify-dyn-wrap">
                <table class="verify-table verify-dyn-table verify-mesh" id="verify-corners">
                    <thead>
                        <tr>
                            <th>{t!("Screw")}</th>
                            <th>{t!("Probed at")}</th>
                            <th>{t!("Bed (G30)")}</th>
                            {has_mesh.then(|| view! { <th>{t!("Mesh")}</th><th>{t!("With the mesh")}</th> })}
                            <th>{t!("Knob")}</th>
                        </tr>
                    </thead>
                    <tbody>
                        {rows.iter().enumerate().map(|(i, r)| {
                            let screw = plan.as_ref().filter(|_| complete).and_then(|p| p.screws.get(i).map(|s| (*s, p.reference == i)));
                            let (class, action) = screw.map(|(s, reference)| turn_text(&s, reference)).unwrap_or(("", String::new()));
                            let label = screw.map(|(s, _)| screw_label(studio, i, s.at)).unwrap_or_else(|| (i + 1).to_string());
                            let covered = report.as_ref().is_none_or(|m| m.covers(r.at[0], r.at[1]));
                            let left_class = if r.left(true).abs() > TRAMMING_TOLERANCE { "verify-mesh-high" } else { "" };
                            view! {
                                <tr>
                                    <th>{label}</th>
                                    <td class="mono">{format!("X{} Y{}", fmt(r.at[0]), fmt(r.at[1]))}</td>
                                    <td>{signed(r.bed)}</td>
                                    {has_mesh.then(|| view! {
                                        <td>{r.mesh.map(signed).unwrap_or_default()}{(!covered).then_some(" *")}</td>
                                        <td class=left_class>{signed(r.left(true))}</td>
                                    })}
                                    <td class=class>{action}</td>
                                </tr>
                            }
                        }).collect_view()}
                    </tbody>
                </table>
            </div>
            {has_mesh.then(|| view! {
                <p class="small">{t!("With the mesh: {spread} mm between the screws, at most {worst} mm off Z0.", spread = fmt(spread(&lefts).unwrap_or(0.0)), worst = fmt(lefts.iter().fold(0.0f64, |m, v| m.max(v.abs()))))}</p>
            })}
            {plan.filter(|_| complete).map(|p| {
                let level = p.level();
                view! {
                    <p class=if level { "small ok" } else { "small" } id="verify-screws-verdict">
                        {match level {
                            true => t!("Every screw within {tol} mm of the reference: the bed is trammed.", tol = fmt(TRAMMING_TOLERANCE)),
                            false => t!("Turn each knob as the table says, then measure again: turning one moves the bed a little at the others, two or three rounds. Seen from above; a full turn moves the bed {pitch} mm.", pitch = fmt(screws.with_untracked(|s| s.pitch))),
                        }}
                    </p>
                    {(p.twist > 2.0 * TRAMMING_TOLERANCE).then(|| view! {
                        <p class="small warn-text">{t!("The bed is twisted: the fourth screw is {twist} mm off the plane of the other three (the bed or the frame). The knobs take it out only by bending the bed; the mesh corrects what is left.", twist = fmt(p.twist))}</p>
                    })}
                    {(with_mesh && !level).then(|| view! {
                        <p class="small">{t!("After turning the knobs the bed mesh no longer matches the bed: home (step 1) and probe the mesh again (step 3) once the screws are done.")}</p>
                    })}
                }
            })}
            {zero.get().and_then(|(first, last)| last.map(|last| (first, last))).map(|(first, last)| {
                let drift = (last - first).abs();
                view! {
                    <p class="small" id="verify-screws-zero">{t!("At the probe point, where the paper test set Z 0: {first} mm before the screws, {last} mm after.", first = format!("{first:+.3}"), last = format!("{last:+.3}"))}</p>
                    {(drift > PROBE_REPEATABILITY).then(|| view! {
                        <p class="small field-error">{t!("It moved {drift} mm while probing: the probe does not repeat itself or Z loses steps. The table is not reliable: check the probe (three probes at one point) and the Z motion before turning anything.", drift = fmt(drift))}</p>
                    })}
                    {(drift <= PROBE_REPEATABILITY && first.abs() > TRAMMING_TOLERANCE).then(|| view! {
                        <p class="small warn-text">{t!("The bed at the probe point is not where the homing found it (a knob turned since, or the Z offset changed): home again before the check with the paper.")}</p>
                    })}
                }
            })}
            {switched.get().then(|| view! {
                <p class="small field-error" id="verify-screws-other-way">
                    {t!("The bed moved the other way than asked at the screws turned: the knobs of this bed turn the other way. The direction is switched; turn them back and as the table says now.")}
                </p>
            })}
            {outside.then(|| view! { <p class="small muted">{t!("* Outside the probed area of the mesh: it holds the height of its edge there.")}</p> })}
            {mesh_off.then(|| view! { <p class="small muted">{t!("The mesh is not applied now: the column with the mesh is what it would leave.")}</p> })}
            {left_too_much.then(|| view! { <p class="small field-error">{t!("The mesh leaves more than {tol} mm at a screw: it does not match the bed (probed before a change of the Z offset or of the knobs, or the screw outside its area). Probe it again (G29).", tol = fmt(TRAMMING_TOLERANCE))}</p> })}
        })
    };
    let text = match with_mesh {
        true => t!("The leveling screws: the probe measures the bed by each one (G30), against the probe point where the paper test set Z 0, and the table tells which way to turn each knob and how much to bring it as high as the reference screw, left as it is. The probe measures the bed itself; the table also shows the mesh there and what is left with it applied."),
        false => t!("The leveling screws: the probe measures the bed by each one (G30), against the probe point where the paper test set Z 0, and the table tells which way to turn each knob and how much to bring it as high as the reference screw, left as it is."),
    };
    step(n, text, view! {
        {screw_settings(ctx, screws, true)}
        <div class="row-actions">
            <button class="btn btn-primary" id="verify-corners-probe" prop:disabled=move || !ctx.idle() || !ctx.homed.get() title=move || ctx.home_blocked() on:click=run>{t!("Probe by the screws (G30)")}</button>
        </div>
        {table}
        {note_view(note)}
    })
}

/// The steps of the bed mesh (`with-mesh-leveling`): probed (`G29`), shown, applied (`M420`) and
/// saved
#[component]
fn MeshSteps(ctx: Ctx, note: Note) -> impl IntoView {
    let studio = ctx.studio;
    let mesh = RwSignal::new(None::<MeshReport>);
    let fade = RwSignal::new(10.0);
    // Reads the state of the leveling after a command (each one reports it)
    let leveling = move |commands: Vec<String>, timeout: u32, done: String| {
        async move {
            let lines = send_all(studio, &commands, timeout).await?;
            let report = parse_mesh(&lines);
            if let Some(f) = report.fade {
                fade.set(f);
            }
            // A short report (M420 S/Z) keeps the grid shown
            mesh.update(|m| match m {
                Some(m) if report.grid.is_empty() => {
                    m.enabled = report.enabled;
                    m.fade = report.fade;
                }
                _ => *m = Some(report),
            });
            Ok(done)
        }
    };
    let probe = move |_| {
        act(ctx, t!("Probing the mesh"), note, move || leveling(powered(studio, vec!["M211 S1".into(), "G29".into()]), LONG_MS, t!("Probed and applied.")))
    };
    let grid = move || {
        mesh.get().filter(|m| !m.grid.is_empty()).map(|m| {
            let (lo, hi) = m.range().unwrap_or((0.0, 0.0));
            let spread = hi - lo;
            let columns = m.grid.first().map(Vec::len).unwrap_or(0);
            view! {
                <div class="verify-dyn-wrap">
                    <table class="verify-table verify-dyn-table verify-mesh">
                        <thead>
                            <tr>
                                <th>{t!("Back")}</th>
                                {(0..columns).map(|i| view! { <th>{i}</th> }).collect_view()}
                            </tr>
                        </thead>
                        <tbody>
                            // The back row on top: as the bed is seen from the front
                            {m.grid.iter().enumerate().rev().map(|(j, row)| view! {
                                <tr>
                                    <th>{j}</th>
                                    {row.iter().map(|h| {
                                        let class = if spread <= 0.0 {
                                            ""
                                        } else if *h >= hi - 1e-9 {
                                            "verify-mesh-high"
                                        } else if *h <= lo + 1e-9 {
                                            "verify-mesh-low"
                                        } else {
                                            ""
                                        };
                                        view! { <td class=class>{format!("{:+.3}", h)}</td> }
                                    }).collect_view()}
                                </tr>
                            }).collect_view()}
                        </tbody>
                    </table>
                </div>
                <p class="small">
                    {t!("From {lo} to {hi} mm: {spread} mm across the bed.", lo = format!("{lo:+.3}"), hi = format!("{hi:+.3}"), spread = fmt(spread))}
                    {(spread > 0.5).then(|| view! { " "<span class="warn-text">{t!("More than 0.5 mm: the mesh corrects it, but the first layers carry the correction. Tramming the bed keeps it small: the probing by the screws (step {step}) tells which knob to turn and how much; then home and probe the mesh again.", step = "6")}</span> })}
                </p>
            }
        })
    };
    let state = move || {
        mesh.get().map(|m| match m.enabled {
            true => t!("The mesh is applied."),
            false => t!("The mesh is not applied."),
        })
    };
    view! {
        {step("3", t!("Probe the bed on the grid: the probe goes to every point (a minute or two), then the head parks at the start of the X and Y travel."), view! {
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-mesh-probe" prop:disabled=move || !ctx.idle() || !ctx.homed.get() title=move || ctx.home_blocked() on:click=probe>{t!("Probe the mesh (G29)")}</button>
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| {
                    act(ctx, t!("Reading the mesh"), note, move || leveling(vec!["M420 V".into()], SHORT_MS, String::new()))
                }>{t!("Show the stored mesh (M420 V)")}</button>
            </div>
            {grid}
        })}
        {step("4", t!("Apply it or not: the motors do not move, the logical Z changes. The correction fades out up to the fade height (0: it never fades)."), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| {
                    act(ctx, t!("Applying the mesh"), note, move || leveling(vec![verify::MESH_ON.into()], SHORT_MS, String::new()))
                }>{t!("Apply (M420 S1)")}</button>
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| {
                    act(ctx, t!("Turning the mesh off"), note, move || leveling(vec![verify::MESH_OFF.into()], SHORT_MS, String::new()))
                }>{t!("Off (M420 S0)")}</button>
                <input class="verify-number" type="number" name="verify-fade-height" aria-label=t!("Fade height (mm)") min="0" step="1" prop:value=move || fade.get().to_string() on:change=move |ev| fade.set(event_target_value(&ev).parse().unwrap_or(10.0)) />
                <span class="small">"mm"</span>
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| {
                    let z = gcode_number(fade.get_untracked().max(0.0));
                    act(ctx, t!("Setting the fade height"), note, move || leveling(vec![format!("M420 Z{z}")], SHORT_MS, String::new()))
                }>{t!("Fade height (M420 Z)")}</button>
            </div>
            <p class="small">{state}</p>
        })}
        {step("5", t!("Save it on the board: the mesh, whether it is applied and the fade height survive the reboot. In the start G-code of the slicer, after G28: M420 S1 (the stored mesh) or G29 (a new one every print)."), view! {
            <div class="row-actions">
                <button class="btn btn-primary" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, t!("Saving"), note, move || async move {
                    send_all(studio, &["M500".into()], SHORT_MS).await.map(|_| t!("Saved on the board (M500)."))
                })>{t!("Save (M500)")}</button>
            </div>
        })}
    }
}

/// A jog of the laser/spindle section: as [jog_button], the bed mesh left as it is (the tool
/// works on the leveled bed)
fn tool_jog_button(ctx: Ctx, note: Note, pos: Position, axis: char, mm: f64, label: String) -> impl IntoView {
    let studio = ctx.studio;
    let feed = if axis == 'Z' { JOG_FEED_Z } else { JOG_FEED * 3.0 };
    view! {
        <button class="btn btn-small" prop:disabled=move || !ctx.idle() || !ctx.homed.get() title=move || ctx.home_blocked() on:click=move |_| act(ctx, t!("Moving"), note, move || async move {
            let mut commands = jog(axis, mm, feed);
            commands.push("M400".into());
            send_all(studio, &powered(studio, commands), LONG_MS).await?;
            pos.set(position(studio).await?);
            Ok(String::new())
        })>{label}</button>
    }
}

/// The laser/spindle of an FDM machine: its offset from the probe (the nozzle without one, `M218`),
/// measured on a mark the
/// nozzle leaves on a sheet of paper. The laser aims with a test fire at 1 % of its power (at most
/// [verify::LASER_TEST_FIRE_S] s, the tip up and back down with it on; off at once with Off (`M410`
/// while it fires), Cancel or STOP); the spindle is never turned on
#[component]
fn LaserSpindleSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let tool = verify::laser_spindle_tool(extruders(studio));
    let note = RwSignal::new(None);
    let pos: Position = RwSignal::new([None; 4]);
    let laser = RwSignal::new(true);
    let with_z = RwSignal::new(true);
    // The test fire is on; its number (a later fire, or Off, cancels the end of an earlier one)
    let firing = RwSignal::new(false);
    let fires = StoredValue::new(0u32);
    // The offset of the board when the tool went to the mark (M218), and the tool is selected
    let board_offset = RwSignal::new(None::<[f64; 3]>);
    let selected = RwSignal::new(false);
    let mark = move || layout(studio).map(|l| {
        let c = middle_of_travel(&l);
        [c[0], c[1]]
    });
    let fire_off = move || {
        fires.update_value(|n| *n += 1);
        firing.set(false);
        ctx.quietly(vec![verify::LASER_OFF.into()]);
    };
    // Off at once: M5 is queued with the motion, it would wait for the rise of the test fire. During
    // a test fire, a quick stop (M410) instead: the laser off at once, the rise (or a jog) stopped
    // where it is, the position kept
    let off_now = move || {
        if firing.get_untracked() {
            fires.update_value(|n| *n += 1);
            firing.set(false);
            if ctx.busy.get_untracked().is_some() {
                ctx.cancel();
            } else if !ctx.stopped.get_untracked() {
                spawn_local(async move {
                    let _ = console::quick_stop(studio, &[]).await;
                    if let Ok(p) = position(studio).await {
                        pos.try_set(p);
                    }
                });
            }
        } else {
            fire_off();
        }
    };
    // Leaving the page: the laser off (at once), and the nozzle selected again (a print after it
    // would run in the frame of the laser/spindle)
    on_cleanup(move || {
        let (on, tool_selected) = (firing.try_get_untracked() == Some(true), selected.try_get_untracked() == Some(true));
        if (on || tool_selected) && studio.console.is_open() {
            spawn_local(async move {
                if on {
                    let _ = console::quick_stop(studio, &[]).await;
                }
                if tool_selected {
                    let _ = send(studio, "T0", SHORT_MS).await;
                }
            });
        }
    });
    let fire = move |_| {
        fires.update_value(|n| *n += 1);
        let this = fires.get_value();
        // On from here (the button disabled, Off stops it at once), while the commands go out
        firing.set(true);
        spawn_local(async move {
            // The tip goes up and back down to where it is now (M114)
            let fired = async {
                let z = position(studio).await?[2].ok_or_else(|| t!("M114 reported no position"))?;
                send_all(studio, &powered(studio, verify::laser_test_fire(z)), SHORT_MS).await
            }
            .await;
            if let Err(e) = fired {
                // M3 may have gone out before the failure: off
                if fires.try_get_value() == Some(this) {
                    firing.try_set(false);
                    let _ = send(studio, verify::LASER_OFF, SHORT_MS).await;
                }
                note.try_set(Some((false, explain(&e))));
                return;
            }
            glue::sleep(verify::LASER_TEST_FIRE_S as i32 * 1000).await;
            // Still the same fire, and the page shown: off by itself
            if ctx.alive() && fires.try_get_value() == Some(this) && firing.try_get_untracked() == Some(true) {
                let _ = send(studio, verify::LASER_OFF, SHORT_MS).await;
                firing.try_set(false);
            }
        });
    };
    let to_mark = move |_| {
        act(ctx, t!("Nozzle to the mark"), note, move || async move {
            let at = mark().ok_or_else(|| t!("No geometry"))?;
            fire_off();
            send_all(studio, &powered(studio, verify::nozzle_to_mark(at)), LONG_MS).await?;
            selected.set(false);
            pos.set(position(studio).await?);
            Ok(t!("Mark the paper right under the nozzle tip (a fine pen dot), then take the tool there."))
        })
    };
    let tool_to_mark = move |_| {
        act(ctx, t!("Laser/spindle to the mark"), note, move || async move {
            let at = mark().ok_or_else(|| t!("No geometry"))?;
            let lines = send(studio, verify::LASER_SPINDLE_OFFSET_QUERY, SHORT_MS).await?;
            let o = verify::parse_laser_spindle_offset(&lines).ok_or_else(|| t!("The board did not report its laser/spindle tool offset (M218): flash a build with it"))?;
            let current = [o[0].unwrap_or(0.0), o[1].unwrap_or(0.0), o[2].unwrap_or(0.0)];
            board_offset.set(Some(current));
            send_all(studio, &powered(studio, verify::laser_spindle_to_mark(tool, at)), LONG_MS).await?;
            selected.set(true);
            pos.set(position(studio).await?);
            Ok(t!(
                "T{tool} selected (offset X {x} Y {y} Z {z} on the board): its tip should be over the mark. Lower it with Z to the focus (the laser: the smallest dot) or until the bit just touches the paper (the spindle, stopped).",
                tool = tool,
                x = fmt(current[0]),
                y = fmt(current[1]),
                z = fmt(current[2])
            ))
        })
    };
    let over_mark = move |_| {
        act(ctx, t!("Measuring the offset"), note, move || async move {
            let at = mark().ok_or_else(|| t!("No geometry"))?;
            let current = board_offset.get_untracked().ok_or_else(|| t!("Take the laser/spindle to the mark first"))?;
            let p = position(studio).await?;
            let (Some(x), Some(y), Some(z)) = (p[0], p[1], p[2]) else { return Err(t!("M114 reported no position")) };
            let offset = verify::laser_spindle_offset_from_mark(current, [x, y, z], [at[0], at[1], 0.0], with_z.get_untracked());
            let mut commands = vec![format!(
                "M218 T{tool} X{} Y{} Z{}",
                gcode_number(offset[0]),
                gcode_number(offset[1]),
                gcode_number(offset[2])
            )];
            if has(studio, "with-eeprom") {
                commands.push("M500".into());
            }
            send_all(studio, &commands, SHORT_MS).await?;
            for (i, axis) in ["x", "y", "z"].into_iter().enumerate() {
                set_axis(ctx, studio_core::machine::targets::LASER_SPINDLE_OFFSET, axis, offset[i]);
            }
            board_offset.set(Some(offset));
            pos.set(position(studio).await?);
            Ok(t!(
                "Laser/spindle tool offset X {x} Y {y} Z {z} (it was X {ox} Y {oy} Z {oz}): on the board (M218, saved with M500) and in the configuration. Check it: away and back, the tip must end over the mark.",
                x = fmt(offset[0]),
                y = fmt(offset[1]),
                z = fmt(offset[2]),
                ox = fmt(current[0]),
                oy = fmt(current[1]),
                oz = fmt(current[2])
            ))
        })
    };
    let check = move |_| {
        act(ctx, t!("Away and back"), note, move || async move {
            let at = mark().ok_or_else(|| t!("No geometry"))?;
            send_all(studio, &powered(studio, verify::away_and_back(at, 10.0)), LONG_MS).await?;
            pos.set(position(studio).await?);
            Ok(t!("Back over the mark: the tip must be right over it."))
        })
    };
    let to_nozzle = move |_| {
        act(ctx, t!("Back to the nozzle"), note, move || async move {
            fire_off();
            send_all(studio, &["T0".to_string(), "M400".to_string()], LONG_MS).await?;
            selected.set(false);
            pos.set(position(studio).await?);
            Ok(t!("T0: the nozzle selected again (the laser/spindle off)."))
        })
    };
    let jog_btn = move |axis: char, mm: f64, label: String| tool_jog_button(ctx, note, pos, axis, mm, label);
    let axes = move || studio.with_resolved(|r| r.xyz()).unwrap_or([true; 3]);
    let homed = move || ctx.homed.get();
    let body = view! {
        <div class="row-actions">
            <label class="verify-check">
                <input type="radio" name="verify-tool-kind" prop:checked=move || laser.get() on:change=move |_| laser.set(true) />
                {t!("A laser")}
            </label>
            <label class="verify-check">
                <input type="radio" name="verify-tool-kind" prop:checked=move || !laser.get() on:change=move |_| { fire_off(); laser.set(false) } />
                {t!("A spindle")}
            </label>
        </div>
        <p class="note small" role="note">
            {move || if laser.get() {
                t!("A laser burns and blinds, also at 1 %: everyone in the room wears the goggles for its wavelength, nothing flammable on the bed but the test sheet, and never look at the dot without them. The test fire lasts {s} s at most; Off, Cancel and STOP (Esc) turn it off at once.", s = verify::LASER_TEST_FIRE_S)
            } else {
                t!("The spindle is never turned on here: keep the hands away from the bit while it moves.")
            }}
        </p>
        {step("1", t!("Home every axis (the bed leveled: the mesh as it is)."), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| home_all(ctx, note, pos, false)>{t!("Home (G28)")}</button>
                <span class="small mono">{move || position_text(pos)}</span>
            </div>
        })}
        {step("2", t!("Lay a sheet of paper on the middle of the bed (taped). The nozzle goes {z} mm above its middle: mark the paper right under the nozzle tip with a fine pen.", z = fmt(verify::MARK_Z)), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() || !homed() title=move || ctx.home_blocked() on:click=to_mark>{t!("Nozzle to the mark (T0)")}</button>
            </div>
        })}
        {step("3", t!("The laser/spindle goes to the same point with the offset of the board (T{tool}): 5 mm up first, the head does not move at the tool change.", tool = tool), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() || !homed() title=move || ctx.home_blocked() on:click=tool_to_mark>{move || t!("Laser/spindle to the mark (T{tool})", tool = tool)}</button>
            </div>
        })}
        {step("4", t!("Bring its tip right over the mark: X and Y, and Z to the focus (the laser) or to touch the paper (the spindle). The laser shows where it hits with a test fire at 1 %: the tip goes {mm} mm up and back down with it on.", mm = fmt(verify::LASER_TEST_FIRE_RISE)), view! {
            <div class="row-actions">
                <Show when=move || laser.get()>
                    <button class="btn btn-danger" id="verify-laser-fire" prop:disabled=move || !ctx.idle() || !selected.get() || firing.get() title=move || ctx.blocked().or_else(|| (!selected.get()).then(tool_not_selected)).or_else(|| firing.get().then(|| t!("The laser is firing: wait until it is off."))) on:click=fire>{t!("Test fire 1 %")}</button>
                </Show>
                <button class="btn" id="verify-laser-off" prop:disabled=move || !studio.console.is_open() title=move || studio.console.closed_reason() on:click=move |_| off_now()>{t!("Off")}</button>
                {move || firing.get().then(|| view! { <span class="field-error small">{t!("Laser on (1 %)")}</span> })}
            </div>
            {move || jog_rows(axes(), &[], jog_btn)}
            <div class="row-actions">
                <span class="small mono">{move || position_text(pos)}</span>
            </div>
        })}
        {step("5", t!("Over the mark: the new offset goes to the board (M218, M500) and to the configuration. Z too when the tip is at the focus (or touching); else Z is kept."), view! {
            <div class="row-actions">
                <label class="switch-label small">
                    <input type="checkbox" id="verify-laser-z" prop:checked=move || with_z.get() on:change=move |ev| with_z.set(event_target_checked(&ev)) />
                    {t!("Z too")}
                </label>
                <button class="btn btn-primary" prop:disabled=move || !ctx.idle() || !selected.get() title=move || ctx.blocked().or_else(|| (!selected.get()).then(tool_not_selected)) on:click=over_mark>{t!("It is over the mark")}</button>
                <button class="btn" prop:disabled=move || !ctx.idle() || !selected.get() title=move || ctx.blocked().or_else(|| (!selected.get()).then(tool_not_selected)) on:click=check>{t!("Check: away and back")}</button>
                <button class="btn" prop:disabled=move || !ctx.idle() || !homed() title=move || ctx.home_blocked() on:click=to_nozzle>{t!("Back to the nozzle (T0)")}</button>
            </div>
        })}
        {note_view(note)}
    };
    section(
        ctx,
        "laser-spindle",
        6,
        t!("Laser/spindle tool"),
        match has(studio, "with-probe") {
            true => t!("The laser or spindle of the printer is the tool T{tool}: selected, the G-code positions are those of its tip. Its offset from the probe is measured here on a mark the nozzle leaves, once the probe offset is right (Positioning, and the paper test): the probe offset counts in the measure.", tool = tool),
            false => t!("The laser or spindle of the printer is the tool T{tool}: selected, the G-code positions are those of its tip. Its offset from the nozzle tip is measured here on a mark the nozzle leaves.", tool = tool),
        },
        body,
        move || {
            fire_off();
            ctx.quietly(vec!["T0".into()]);
        },
    )
}

#[component]
fn HeatersSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    let hot_end = has(studio, "with-hot-end");
    let bed = has(studio, "with-hot-bed");
    let chamber = has(studio, "with-chamber");
    let extruders = extruders(studio);
    let thermistors = RwSignal::new(Vec::<verify::Thermistor>::new());
    let polling = RwSignal::new(false);
    poll_temperatures(ctx, polling);
    let read = move || {
        act(ctx, t!("Reading the thermistors"), note, move || async move {
            let lines = send(studio, "M802", SHORT_MS).await?;
            thermistors.set(parse_m802(&lines));
            let _ = send(studio, "M105", SHORT_MS).await;
            Ok(String::new())
        })
    };
    // The calibration assistant of the thermistors (its ⓘ)
    let assistant = RwSignal::new(false);
    let table = move || {
        let list = thermistors.get();
        (!list.is_empty()).then(|| {
            let rows = list
                .into_iter()
                .map(|t| {
                    let name = match t.heater {
                        'B' => t!("Bed"),
                        'C' => t!("Chamber"),
                        _ => t!("Hot-end"),
                    };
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
                            <td class="mono small" title=t.sample.map(|s| t!("ADC sample {sample} of 4095", sample = s))>{adc_text(&t).unwrap_or_else(|| "\u{2014}".into())}</td>
                            <td class="mono small">{format!("{:.0} \u{3a9} @25 \u{b0}C, \u{3b2} {:.0}, pull-up {:.0} \u{3a9}", t.r25, t.beta, t.pull_up)}</td>
                            <td class=class>{verdict}</td>
                        </tr>
                    }
                })
                .collect_view();
            view! {
                <table class="verify-table small">
                    <thead><tr><th>{t!("Heater")}</th><th>{t!("Resistance")}</th><th>{t!("Temperature")}</th><th>{t!("ADC pin")}</th><th>{t!("Model")}</th><th><span class="visually-hidden">{t!("Check")}</span></th></tr></thead>
                    <tbody>{rows}</tbody>
                </table>
            }
        })
    };
    let temps_text = move || {
        let t = temps(studio);
        let part = |name: String, h: Option<verify::HeaterTemp>| h.map(|h| t!("{name} {current} \u{b0}C / {target}", name = name, current = fmt(h.current), target = fmt(h.target)));
        // Every hot-end with more than one extruder (`T0:`...), else the one of `T:`
        let hot_ends: Vec<Option<String>> = match t.hot_ends.is_empty() {
            true => vec![part(t!("Hot-end"), t.hot_end)],
            false => t.hot_ends.iter().enumerate().map(|(n, h)| part(t!("Hot-end T{n}", n = n), Some(*h))).collect(),
        };
        hot_ends.into_iter().chain([part(t!("Bed"), t.bed), part(t!("Chamber"), t.chamber)]).flatten().collect::<Vec<_>>().join(" \u{b7} ")
    };
    let he_target = RwSignal::new(200.0f64);
    let bed_target = RwSignal::new(60.0f64);
    let chamber_target = RwSignal::new(40.0f64);
    // The hot-end autotuned (`M303 E<n>`), with more than one extruder
    let hot_end_index = RwSignal::new(0usize);
    // `heater`: the hot-end of an extruder (0...), the bed (-1) or the chamber (-2), as M303 E
    let autotune = move |heater: i32| {
        let limits = limits(studio);
        let (target, max) = match heater {
            -2 => (chamber_target.get_untracked(), limits.chamber),
            -1 => (bed_target.get_untracked(), limits.bed),
            _ => (he_target.get_untracked(), limits.hot_end),
        };
        let target = target.clamp(30.0, max);
        ctx.heated.set_value(true);
        polling.set(false);
        // The Cancel turns the heater off: a new target ends the autotune
        let undo = vec![verify::heater_off(heater, extruders)];
        act_undoing(ctx, t!("PID autotune (several minutes)"), note, undo, move || async move {
            let lines = send_all(studio, &powered(studio, vec![format!("M303 E{heater} S{} C8 U1", gcode_number(target))]), LONG_MS).await?;
            let [p, i, d] = parse_pid(&lines).ok_or_else(|| t!("The autotune failed: see the console."))?;
            send_all(studio, &["M500".into()], SHORT_MS).await?;
            // In the configuration too, so that the next firmware has it (Heaters and thermistors)
            match pid_params(heater) {
                Some(names) => {
                    for (name, v) in names.iter().zip([p, i, d]) {
                        set_number(ctx, name, v);
                    }
                    Ok(t!("Kp {p} Ki {i} Kd {d}: applied (U1), saved (M500) and set in the configuration (Heaters and thermistors).", p = fmt(p), i = fmt(i), d = fmt(d)))
                }
                None => Ok(t!("Kp {p} Ki {i} Kd {d}: applied (U1) and saved (M500).", p = fmt(p), i = fmt(i), d = fmt(d))),
            }
        })
    };
    let fan_note = RwSignal::new(None);
    let fan = has(studio, "with-fan-layer");
    let body = view! {
        {step("1", t!("With the heaters cold, read the thermistors: each must read about the room temperature. M802 also gives the resistance it measures, to tell an open or shorted thermistor from a wrong model."), view! {
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-thermistors" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| read()>{t!("Read the thermistors (M802)")}</button>
                <button
                    class="btn"
                    id="verify-thermistor-help"
                    title=t!("Adjust the pull-up resistances with a multimeter measurement")
                    aria-haspopup="dialog"
                    on:click=move |_| assistant.set(true)
                >
                    <span class="info-glyph" aria-hidden="true">"i"</span>
                    {t!("Adjust the resistances")}
                </button>
                <span class="small">{temps_text}</span>
            </div>
            {table}
            {move || assistant.get().then(|| thermistor_assistant(ctx, thermistors, assistant, read))}
        })}
        {hot_end.then(|| step("2", t!("Hot-end PID autotune: it heats and cools around the target a few times (several minutes) and sets the PID constants. Stay by the machine."), view! {
            <div class="row-actions">
                <input class="verify-number" type="number" name="verify-pid-hot-end" aria-label=t!("Hot-end temperature (\u{b0}C)") min="30" max=move || limits(studio).hot_end.to_string() prop:value=move || he_target.get().to_string() on:change=move |ev| he_target.set(event_target_value(&ev).parse().unwrap_or(200.0)) />
                <span class="small">"\u{b0}C"</span>
                {(extruders > 1).then(|| view! {
                    <select id="verify-autotune-extruder" aria-label=t!("Extruder") on:change=move |ev| hot_end_index.set(event_target_value(&ev).parse().unwrap_or(0))>
                        {(0..extruders).map(|n| view! { <option value=n.to_string() prop:selected=move || hot_end_index.get() == n>{format!("T{n}")}</option> }).collect_view()}
                    </select>
                })}
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| autotune(hot_end_index.get_untracked() as i32)>{t!("Autotune the hot-end (M303)")}</button>
            </div>
        }))}
        {bed.then(|| step("3", t!("Bed PID autotune, the same at the bed temperature (slower: the bed is big)."), view! {
            <div class="row-actions">
                <input class="verify-number" type="number" name="verify-pid-bed" aria-label=t!("Bed temperature (\u{b0}C)") min="30" max=move || limits(studio).bed.to_string() prop:value=move || bed_target.get().to_string() on:change=move |ev| bed_target.set(event_target_value(&ev).parse().unwrap_or(60.0)) />
                <span class="small">"\u{b0}C"</span>
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| autotune(-1)>{t!("Autotune the bed (M303)")}</button>
            </div>
        }))}
        {chamber.then(|| step("4", t!("Chamber PID autotune, at the temperature of the enclosure for the material (ABS about 40 \u{b0}C). The air warms slowly: it can take an hour. Close the enclosure."), view! {
            <div class="row-actions">
                <input class="verify-number" type="number" name="verify-pid-chamber" aria-label=t!("Chamber temperature (\u{b0}C)") min="30" max=move || limits(studio).chamber.to_string() prop:value=move || chamber_target.get().to_string() on:change=move |ev| chamber_target.set(event_target_value(&ev).parse().unwrap_or(40.0)) />
                <span class="small">"\u{b0}C"</span>
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| autotune(-2)>{t!("Autotune the chamber (M303 E-2)")}</button>
            </div>
        }))}
        {fan.then(|| step("5", t!("The layer fan must spin and stop."), view! {
            <div class="row-actions">
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, t!("Fan on"), fan_note, move || async move {
                    send_all(studio, &powered(studio, vec!["M106 S128".into()]), SHORT_MS).await.map(|_| t!("Fan at half speed: does it spin?"))
                })>{t!("Fan 50% (M106)")}</button>
                <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, t!("Fan off"), fan_note, move || async move {
                    send_all(studio, &["M107".into()], SHORT_MS).await.map(|_| t!("Fan off."))
                })>{t!("Off (M107)")}</button>
            </div>
            {note_view(fan_note)}
        }))}
        <div class="row-actions">
            <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, t!("Heaters off"), note, move || async move {
                send_all(studio, &heaters_off(studio), SHORT_MS).await.map(|_| t!("Heaters off."))
            })>{t!("All heaters off")}</button>
        </div>
        {note_view(note)}
    };
    // Done: the heaters and the fan off, no more polling
    let on_done = move || {
        polling.set(false);
        let mut commands = verify::heaters_off(hot_end, extruders, bed, chamber);
        if fan {
            commands.push("M107".into());
        }
        ctx.quietly(commands);
    };
    section(ctx, "heaters", 7, t!("Heaters"), t!("The thermistors read right, and the heaters hold their temperature (PID)."), body, on_done)
}

/// The voltage of the ADC pin of a thermistor and the reference of its ADC (`M802`, printhor 0.1.0
/// on): `3.141 V / 3.273 V (measured)`
fn adc_text(t: &verify::Thermistor) -> Option<String> {
    let (pin, reference) = (t.adc_mv?, t.reference_mv?);
    let (pin, reference) = (format!("{:.3}", pin / 1000.0), format!("{:.3}", reference / 1000.0));
    Some(match t.reference_measured {
        true => t!("{pin} V / {reference} V (measured)", pin = pin, reference = reference),
        false => t!("{pin} V / {reference} V (nominal)", pin = pin, reference = reference),
    })
}

/// The name of a heater of `M802` (`T`, `B`, `C`)
fn heater_name(heater: char) -> String {
    match heater {
        'B' => t!("Bed"),
        'C' => t!("Chamber"),
        _ => t!("Hot-end"),
    }
}

/// The calibration assistant of the thermistors (the ⓘ of Heaters): what the user measures with
/// a multimeter gives the pull-up resistance that makes printhor read it (see
/// `studio_core::thermistor`). The pull-up is a build setting: it is set in the configuration, for
/// the next build. Shown while `open`; `read` reads the thermistors again (`M802`)
fn thermistor_assistant(ctx: Ctx, thermistors: RwSignal<Vec<verify::Thermistor>>, open: RwSignal<bool>, read: impl Fn() + Copy + Send + Sync + 'static) -> impl IntoView {
    let studio = ctx.studio;
    // The heater (its `M802` letter), what was measured and its values as typed
    let heater = RwSignal::new(thermistors.with_untracked(|l| l.first().map_or('T', |t| t.heater)));
    let measurement = RwSignal::new(Measurement::Resistance);
    let value = RwSignal::new(String::new());
    let supply = RwSignal::new(String::new());
    let applied: Note = RwSignal::new(None);
    let close = move || open.set(false);
    let current = move || thermistors.with(|l| l.iter().find(|t| t.heater == heater.get()).or(l.first()).copied());
    // What the measurement says, once a value is typed
    let result = Memo::new(move |_| -> Option<(verify::Thermistor, Result<Calibration, Refusal>)> {
        let t = current()?;
        let v = parse_value(&value.get())?;
        let s = match measurement.get() {
            Measurement::AdcVoltage => parse_value(&supply.get()),
            _ => None,
        };
        Some((t, calibrate(&t, measurement.get(), v, s)))
    });
    // A new choice clears the note of what was set
    Effect::new(move |_| {
        heater.track();
        measurement.track();
        value.track();
        supply.track();
        applied.set(None);
    });

    let heaters = move || {
        let list = thermistors.get();
        (list.len() > 1).then(|| {
            view! {
                <label class="assistant-field">
                    <span>{t!("Heater")}</span>
                    <select id="thermistor-heater" on:change=move |ev| heater.set(event_target_value(&ev).chars().next().unwrap_or('T'))>
                        {list
                            .iter()
                            .map(|t| {
                                let h = t.heater;
                                view! { <option value=h.to_string() prop:selected=move || heater.get() == h>{heater_name(h)}</option> }
                            })
                            .collect_view()}
                    </select>
                </label>
            }
        })
    };
    let reading = move || {
        current().map(|t| {
            let adc = adc_text(&t).map(|a| t!("; at the ADC pin {adc}", adc = a)).unwrap_or_default();
            let text = t!(
                "{heater}: printhor reads {resistance} \u{3a9} ({celsius} \u{b0}C) with a {pull_up} \u{3a9} pull-up{adc}.",
                heater = heater_name(t.heater),
                resistance = format!("{:.0}", t.resistance),
                celsius = fmt(t.celsius),
                pull_up = format!("{:.0}", t.pull_up),
                adc = adc,
            );
            view! { <p class="small" id="thermistor-reading">{text}</p> }
        })
    };
    let choice = move |m: Measurement, id: &'static str, label: String| {
        view! {
            <label class="assistant-choice">
                <input type="radio" name="thermistor-measurement" id=id prop:checked=move || measurement.get() == m on:change=move |_| measurement.set(m) />
                <span>{label}</span>
            </label>
        }
    };
    let how_to = move || match measurement.get() {
        Measurement::Resistance => t!(
            "Read the thermistors with the heaters cold, then turn the board off, unplug the thermistor and measure across its two wires (the 200 k\u{3a9} range). Do it at once, holding the plug, not the bead: the warmth of the fingers changes it. The most precise: no voltage is involved."
        ),
        Measurement::AdcVoltage => t!(
            "The board on, the heaters cold and the thermistor plugged in: measure from a GND pin of the board to the signal pin of the thermistor connector. Then measure the 3.3 V (from GND to a 3.3 V pin) with the same multimeter and enter it too: its error cancels out. Without it, the reference of the board is used, much less precise (at room temperature, 10 mV are about 1.5 \u{b0}C)."
        ),
        Measurement::Supply => t!(
            "The board on: measure from a GND pin to a 3.3 V pin. The reading is ratiometric (the supply cancels out), so this only checks the reference the board measured (STM32G0, L4, F4: vref in M802) against the multimeter. To adjust the pull-up, measure the resistance or the voltage at the thermistor."
        ),
    };
    let value_label = move || match measurement.get() {
        Measurement::Resistance => t!("Resistance (\u{3a9}, or 105k)"),
        Measurement::AdcVoltage => t!("Voltage at the thermistor (V)"),
        Measurement::Supply => t!("3.3 V supply (V)"),
    };

    // Sets the pull-up of the result in the configuration: for its heater, or for every heater
    // with the same pull-up now (the same resistor on the board)
    let set = move |every: bool| {
        let Some((t, Ok(c))) = result.get_untracked() else { return };
        let heaters: Vec<char> = match every {
            true => thermistors.with_untracked(|l| l.iter().filter(|o| o.pull_up == t.pull_up).map(|o| o.heater).collect()),
            false => vec![t.heater],
        };
        let known = |name: &str| studio.with_resolved(|r| r.params().iter().any(|p| p.name == name)).unwrap_or(false);
        let params: Vec<&'static str> = heaters.into_iter().map(pull_up_param).filter(|p| known(p)).collect::<BTreeSet<_>>().into_iter().collect();
        if params.is_empty() {
            applied.set(Some((false, t!("The configuration has no pull-up parameter for this heater."))));
            return;
        }
        let value = gcode_number(c.pull_up);
        ctx.studio.update_spec(|s| {
            for p in &params {
                s.overrides.insert(p.to_string(), ParamValue::Scalar(value.clone()));
            }
        });
        ctx.changed.set(true);
        applied.set(Some((
            true,
            t!("{params} = {value} set in the configuration: build and flash it, then read the thermistors again.", params = params.join(", "), value = value),
        )));
    };
    let outcome = move || {
        let (t, r) = result.get()?;
        let c = match r {
            Err(refusal) => {
                let text = match refusal {
                    Refusal::NoReading => t!("There is no resistance to compare with: the thermistor reads open or shorted. Fix the wiring and read it again."),
                    Refusal::NoAdcReport => t!("This firmware does not report the voltages of its ADC: update it, or measure the resistance or the voltage at the thermistor."),
                    Refusal::Ratiometric => t!("This board does not measure the reference of its ADC: the supply cannot be compared, nor does it change the reading (it is ratiometric). Measure the resistance or the voltage at the thermistor."),
                    Refusal::Impossible => t!("That cannot be right: a voltage is above zero and below the supply, a resistance above zero."),
                };
                return Some(view! { <p class="field-error small" id="thermistor-result">{text}</p> }.into_any());
            }
            Ok(c) => c,
        };
        let accuracy = match c.uncertainty.is_finite() {
            true => format!("\u{b1} {:.1} \u{b0}C", c.uncertainty),
            false => t!("(no accuracy at all)"),
        };
        let (class, advice) = match c.advice() {
            Advice::Keep => ("ok", t!("Keep the pull-up: the difference is within the accuracy of the measurement, or the tolerance of the resistor (1 %).")),
            Advice::Change => ("warn-text", t!("Use a {pull_up} \u{3a9} pull-up: printhor will read what you measured.", pull_up = format!("{:.0}", c.pull_up))),
            Advice::Implausible => (
                "field-error",
                t!("Too far from the pull-up in use to be the resistor: check the measurement, and that the thermistor is the model configured (nominal resistance, beta)."),
            ),
        };
        let shared = thermistors.with_untracked(|l| l.iter().any(|o| o.heater != t.heater && o.pull_up == t.pull_up));
        let change = c.advice() == Advice::Change;
        let param = pull_up_param(t.heater);
        let value = gcode_number(c.pull_up);
        Some(
            view! {
                <div id="thermistor-result">
                    <dl class="facts thermistor-facts">
                        <dt>{t!("Thermistor")}</dt>
                        <dd class="mono">{format!("{:.0} \u{3a9} \u{b7} {} \u{b0}C {accuracy}", c.resistance, fmt(c.celsius))}</dd>
                        <dt>{t!("printhor reads")}</dt>
                        <dd class="mono">{format!("{} \u{b0}C", fmt(c.celsius_now))}</dd>
                        <dt>{t!("Pull-up")}</dt>
                        <dd class="mono">{format!("{:.0} \u{3a9} ({:+.1} %)", c.pull_up, c.change() * 100.0)}</dd>
                        <dt>{t!("At 200 \u{b0}C")}</dt>
                        <dd>{t!("what reads 200 \u{b0}C now is {real} \u{b0}C", real = format!("{:.1}", c.real_at_200))}</dd>
                    </dl>
                    <p class=format!("{class} small") id="thermistor-advice">{advice}</p>
                    {change.then(|| view! {
                        <div class="row-actions">
                            <button class="btn btn-primary" id="thermistor-set" on:click=move |_| set(false)>{t!("Set in the configuration ({param} = {value})", param = param, value = value.clone())}</button>
                            {shared.then(|| view! {
                                <button class="btn" id="thermistor-set-all" on:click=move |_| set(true)>{t!("For every heater with a {pull_up} \u{3a9} pull-up", pull_up = format!("{:.0}", t.pull_up))}</button>
                            })}
                        </div>
                    })}
                </div>
            }
            .into_any(),
        )
    };

    view! {
        <div class="modal-backdrop modal-backdrop-top" on:click=move |_| close()>
            <div
                class="modal panel thermistor-assistant"
                id="thermistor-dialog"
                role="dialog"
                aria-modal="true"
                aria-labelledby="thermistor-title"
                tabindex="-1"
                on:click=|ev| ev.stop_propagation()
                on:keydown=move |ev| {
                    if ev.key() == "Escape" {
                        close();
                    }
                }
            >
                <header class="panel-head modal-head">
                    <h2 id="thermistor-title">{t!("Adjust the thermistor resistances")}</h2>
                    <button class="btn btn-small" aria-label=t!("Close") on:click=move |_| close()>"\u{2715}"</button>
                </header>
                <div class="panel-body">
                    <p class="muted small">
                        {t!("printhor reads each thermistor through a divider: a pull-up resistor from the 3.3 V of the ADC to its pin, the thermistor from the pin to ground. The pull-up must be the one on the board: a wrong one shifts every temperature, more when hot. Measure one of these with a multimeter and the assistant works out the pull-up.")}
                    </p>
                    {move || match thermistors.with(|l| l.is_empty()) {
                        true => view! {
                            <div class="row-actions">
                                <span class="small">{t!("Read the thermistors first, with the heaters cold.")}</span>
                                <button class="btn btn-primary" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| read()>{t!("Read the thermistors (M802)")}</button>
                            </div>
                        }
                        .into_any(),
                        false => view! { {heaters} {reading} }.into_any(),
                    }}
                    <fieldset class="assistant-choices">
                        <legend class="small">{t!("What did you measure?")}</legend>
                        {choice(Measurement::Resistance, "thermistor-by-resistance", t!("The resistance of the thermistor, unplugged (the most precise)"))}
                        {choice(Measurement::AdcVoltage, "thermistor-by-voltage", t!("The voltage at the thermistor, plugged in"))}
                        {choice(Measurement::Supply, "thermistor-by-supply", t!("The 3.3 V supply of the board"))}
                    </fieldset>
                    <p class="small assistant-how-to">{how_to}</p>
                    <div class="assistant-inputs">
                        <label class="assistant-field">
                            <span>{value_label}</span>
                            <input class="verify-number" id="thermistor-value" type="text" inputmode="decimal" autocomplete="off" prop:value=move || value.get() on:input=move |ev| value.set(event_target_value(&ev)) />
                        </label>
                        {move || (measurement.get() == Measurement::AdcVoltage).then(|| view! {
                            <label class="assistant-field">
                                <span>{t!("3.3 V supply, same multimeter (V, optional)")}</span>
                                <input class="verify-number" id="thermistor-supply" type="text" inputmode="decimal" autocomplete="off" prop:value=move || supply.get() on:input=move |ev| supply.set(event_target_value(&ev)) />
                            </label>
                        })}
                    </div>
                    {outcome}
                    {note_view(applied)}
                    <p class="muted small">
                        {t!("Only the pull-up is adjusted: it is the part of the circuit that belongs to the board. If the temperature is still wrong when hot, the thermistor model is (nominal resistance, beta: Parameters > Heaters).")}
                    </p>
                    <div class="row-actions modal-actions">
                        <button class="btn" on:click=move |_| close()>{t!("Close")}</button>
                    </div>
                </div>
            </div>
        </div>
    }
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
    // Homed, then over the center (where the test starts and ends): the homing parks the head at
    // the start of the X/Y travel
    let home = move |_| {
        act(ctx, t!("Homing"), note, move || async move {
            let layout = layout(studio).ok_or_else(|| t!("No geometry"))?;
            send_all(studio, &powered(studio, speed_test_home(&layout)), LONG_MS).await?;
            ctx.homed.set(true);
            ctx.middle.set(false);
            Ok(t!("Homed and over the center."))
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
                        <th scope="col">{t!("Axis")}</th>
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
        {step("1", t!("Home (the nozzle then goes over the center), then put a small mark (a piece of tape) on the bed right under it."), view! {
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-speed-home" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=home>{t!("Home (G28)")}</button>
                {move || ctx.homed.get().then(|| view! { <span class="ok small">{t!("Homed \u{2713}")}</span> })}
            </div>
        })}
        {step("2", match rows {
            3 => t!("Pick the target speed and run the test: three squares and their diagonals around the center, then Z up and down, at half and then at full speed. Watch and listen."),
            _ => t!("Pick the target speed and run the test: three squares and their diagonals around the center, at half and then at full speed. Watch and listen."),
        }, view! {
            {table_view}
            <div class="row-actions">
                <button class="btn" id="verify-speed-50" prop:disabled=move || !ctx.can_move() || !ctx.homed.get() title=move || ctx.home_blocked() on:click=move |_| run(0.5)>{t!("Run at 50%")}</button>
                <button class="btn btn-primary" id="verify-speed-100" prop:disabled=move || !ctx.can_move() || !ctx.homed.get() title=move || ctx.home_blocked() on:click=move |_| run(1.0)>{t!("Run at 100%")}</button>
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
                        <button class="btn btn-small btn-primary" id="verify-speed-keep" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=keep>{t!("Keep these limits")}</button>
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
    section(ctx, "speed", 8, t!("Speed and acceleration"), t!("The machine moves smoothly at its top speed and acceleration, without losing steps."), body, || {})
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

/// What the MCU bench ran against and what it found
#[derive(Clone)]
struct McuResult {
    timing: mcu::Timing,
    axes: Vec<mcu::Axis>,
    report: mcu::Report,
    metrics: Option<mcu::Metrics>,
    benches: Vec<mcu::Bench>,
}

/// The axes as the board runs them (`M503`: `M92`, `M203`, `M201`, `M800`), else as configured
fn mcu_axes(studio: Studio, report: &studio_core::console::Report) -> Vec<mcu::Axis> {
    let rows = if has(studio, "with-z-axis") { 3 } else { 2 };
    DYN_AXES[..rows]
        .iter()
        .filter_map(|&name| {
            let lower = name.to_ascii_lowercase().to_string();
            let steps = report.get("M92").and_then(|w| w.get(&name).copied()).or_else(|| {
                Some(axis_value(studio, "DEFAULT_UNITS_PER_WU", &lower)? * axis_value(studio, "DEFAULT_MICRO_STEPS_PER_AXIS", &lower)?)
            })?;
            let d = Dynamics::of_report(report, name).or_else(|| config_dynamics(studio, name))?;
            Some(mcu::Axis { name, steps_per_mm: steps, speed: d.speed, accel: d.accel, jerk: d.jerk })
        })
        .collect()
}

/// The timing of the build as configured (the board reports its own with `M800`/`M801`)
fn config_timing(studio: Studio) -> Option<mcu::Timing> {
    let t = mcu::Timing {
        clock: scalar(studio, "STEP_PLANNER_CLOCK_FREQUENCY")?,
        sampling: scalar(studio, "MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY")?,
        queue: scalar(studio, "SEGMENT_QUEUE_SIZE"),
        windows: scalar(studio, "U_SEGMENT_QUEUE_SIZE"),
    };
    t.is_valid().then_some(t)
}

fn level_mark(level: mcu::Level) -> (&'static str, &'static str) {
    match level {
        mcu::Level::Ok => ("\u{2713}", "ok"),
        mcu::Level::Warn => ("!", "warn-text"),
        mcu::Level::Bad => ("\u{2717}", "error-text"),
    }
}

/// The MCU bench (advanced view, with `motion-metrics` or `mcu-bench`): the usual moves without
/// extruding at the limits of the board, then what the MCU measured on itself (`M800`, `M801`)
/// against them and the timing of the build
#[component]
fn McuSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note = RwSignal::new(None);
    let pos: Position = RwSignal::new([None; 4]);
    let result = RwSignal::new(None::<McuResult>);
    let home = move |_| home_all(ctx, note, pos, false);
    let run = move |_| {
        result.set(None);
        act_undoing(ctx, t!("MCU bench"), note, Vec::new(), move || async move {
            let (with_metrics, with_bench) = (has(studio, "motion-metrics"), has(studio, "mcu-bench"));
            let layout = layout(studio).ok_or_else(|| t!("No geometry"))?;
            let report = studio_core::console::parse_report(&send(studio, "M503", SHORT_MS).await?);
            let axes = mcu_axes(studio, &report);
            let speed = |name: char| axes.iter().find(|a| a.name == name).map(|a| a.speed);
            let (Some(x), Some(y)) = (speed('X'), speed('Y')) else {
                return Err(t!("The board reported no top speed for X and Y (M203)."));
            };
            let z = speed('Z').zip(mcu::bench_z_stroke(&layout));
            // Arcs only when the board says it has them (M115 reports its capabilities with
            // marlin-compat: its build may not be the configuration), else the curve as lines
            let arcs = mcu::capability(&send(studio, "M115", SHORT_MS).await?, "ARCS").unwrap_or(false);
            let moves = mcu::bench_moves(&layout, mcu::bench_half(&layout), [x, y], z, arcs);
            // The metrics of these moves only
            if with_metrics {
                send_all(studio, &["M800 S0".into()], SHORT_MS).await?;
            }
            send_all(studio, &powered(studio, moves), LONG_MS).await?;
            let metrics = match with_metrics {
                true => mcu::parse_m800(&send(studio, "M800", SHORT_MS).await?),
                false => None,
            };
            // With the machine still: they hold the board while they run
            let benches = match with_bench {
                true => mcu::parse_m801(&send(studio, "M801", LONG_MS).await?),
                false => Vec::new(),
            };
            let timing = metrics
                .as_ref()
                .and_then(mcu::Metrics::timing)
                .or_else(|| mcu::bench_timing(&benches))
                .or_else(|| config_timing(studio))
                .ok_or_else(|| t!("The timing of the build is unknown."))?;
            let report = mcu::analyze(&timing, &axes, has(studio, "with-motion-core-xy-kinematics"), metrics.as_ref(), &benches);
            result.set(Some(McuResult { timing, axes, report, metrics, benches }));
            Ok(String::new())
        })
    };
    let report = move || {
        result.get().map(|r| {
            let (mark, class) = level_mark(r.report.level);
            let t = r.timing;
            let queues = [
                t.queue.map(|q| t!("Move queue {n}", n = q)),
                t.windows.map(|w| t!("{n} step windows ahead ({ms} ms)", n = w, ms = fmt(w * t.window_us() / 1000.0))),
            ]
            .into_iter()
            .flatten()
            .collect::<Vec<_>>()
            .join(" \u{b7} ");
            let advice: Vec<(mcu::Level, String, String)> =
                r.report.rows.iter().filter(|row| row.level != mcu::Level::Ok).map(|row| (row.level, row.what.clone(), row.advice.clone())).collect();
            view! {
                <p class=format!("verify-mcu-verdict {class}") id="verify-mcu-verdict"><strong>{mark}" "</strong>{r.report.verdict()}</p>
                <p class="small">
                    {t!("Measured at the limits of the board and the timing of the build: step clock {clock} Hz (a tick every {tick} µs), sampling {sampling} Hz (a window every {window} ms).", clock = fmt(t.clock), tick = fmt(t.tick_us()), sampling = fmt(t.sampling), window = fmt(t.window_us() / 1000.0))}
                    {(!queues.is_empty()).then(|| format!(" {queues}."))}
                </p>
                <div class="verify-dyn-wrap">
                    <table class="verify-table verify-mcu-axes">
                        <thead>
                            <tr>
                                <th>{t!("Axis")}</th>
                                <th>{t!("Steps/mm")}</th>
                                <th>{t!("Speed")}" (mm/s)"</th>
                                <th>{t!("Acceleration")}" (mm/s\u{b2})"</th>
                                <th>{t!("Jerk")}" (mm/s\u{b3})"</th>
                            </tr>
                        </thead>
                        <tbody>
                            {r.axes.iter().map(|a| view! {
                                <tr>
                                    <th>{a.name.to_string()}</th>
                                    <td>{fmt(a.steps_per_mm)}</td>
                                    <td>{fmt(a.speed)}</td>
                                    <td>{fmt(a.accel)}</td>
                                    <td>{fmt(a.jerk)}</td>
                                </tr>
                            }).collect_view()}
                        </tbody>
                    </table>
                </div>
                <div class="verify-dyn-wrap">
                    <table class="verify-table verify-mcu-report" id="verify-mcu-report">
                        <tbody>
                            {r.report.rows.iter().map(|row| {
                                let (mark, class) = level_mark(row.level);
                                view! {
                                    <tr>
                                        <td class=class>{mark}</td>
                                        <th>{row.what.clone()}</th>
                                        <td class="mono">{row.measured.clone()}</td>
                                        <td class="small">{row.against.clone()}</td>
                                    </tr>
                                }
                            }).collect_view()}
                        </tbody>
                    </table>
                </div>
                {(!advice.is_empty()).then(|| view! {
                    <ul class="verify-rules small">
                        {advice.into_iter().map(|(level, what, text)| {
                            let (mark, class) = level_mark(level);
                            view! { <li><span class=class>{mark}</span>" "<strong>{what}</strong>": "{text}</li> }
                        }).collect_view()}
                    </ul>
                })}
                <details class="small">
                    <summary>{t!("What the board reported")}</summary>
                    <pre class="mono">
                        {r.metrics.as_ref().map(|m| m.0.iter().map(|(k, v)| format!("M800 {k} = {v}\n")).collect::<String>())}
                        {r.benches.iter().map(|b| format!("M801 {}: {} {}\n", b.name, b.value, b.unit)).collect::<String>()}
                    </pre>
                </details>
            }
        })
    };
    let body = view! {
        {step("1", t!("Home every axis: the bench moves the head over the bed (without extruding)."), view! {
            <div class="row-actions">
                <button class="btn" id="verify-mcu-home" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=home>{t!("Home (G28)")}</button>
                <span class="small mono">{move || position_text(pos)}</span>
            </div>
        })}
        {step("2", t!("Run the bench at the limits of the board (M203, M201, M800: the configuration, or what the speed test kept): squares and diagonals at the top speeds (the step rate), a curve of short segments (the planner) and Z strokes, then the micro-benchmarks (M801) with the machine still. A minute or less."), view! {
            <div class="row-actions">
                <button class="btn btn-primary" id="verify-mcu-run" prop:disabled=move || !ctx.can_move() || !ctx.homed.get() title=move || ctx.home_blocked() on:click=run>{t!("Run the MCU bench")}</button>
            </div>
            {report}
        })}
        {note_view(note)}
    };
    section(ctx, "mcu", 9, t!("MCU performance"), t!("What the microcontroller can do at the speed, acceleration and jerk selected, and the timing of the build: the step rate, the step interrupt, the windows and the planner, measured on the board."), body, || {})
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
            <button class="btn btn-primary" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, t!("Saving"), note, move || async move {
                send_all(studio, &["M500".into()], SHORT_MS).await.map(|_| t!("Saved on the board (M500)."))
            })>{t!("Save on the board (M500)")}</button>
            <button class="btn" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| act(ctx, t!("Releasing the motors"), note, move || async move {
                ctx.forget_position();
                let mut commands = heaters_off(studio);
                commands.push("M84".into());
                send_all(studio, &commands, SHORT_MS).await.map(|_| t!("Heaters off, motors released."))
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
            <button class="btn btn-small" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| board_settings(false)>{t!("Copy")}</button>
            <button class="btn btn-small" prop:disabled=move || !ctx.idle() title=move || ctx.blocked() on:click=move |_| board_settings(true)>{t!("Download")}</button>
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
    section(ctx, "finish", 10, t!("Save"), t!("The settings found at runtime are saved on the board (M500); the build settings are in the configuration."), body, || {})
}
