//! Step 9: calibration tests. Short calibration prints (about five minutes each, a few millimeters tall)
//! generated for the machine of the configuration (`studio_core::print_tests`): parametrized here,
//! streamed to the board over the console (or saved as a `.gcode` file), and what the best
//! result says applied at once (`M900`, `M207`... then `M500`), to the configuration (the next
//! build) or to the slicer.
//!
//! First the test profile: the features of the firmware the tests take into account (pressure
//! advance, volumetric extrusion, firmware retraction, input shaping), with what the configuration
//! and the board have of each. Each test prints its calibration (a row of results) or its
//! validation (a single result at the current setting: the board's, the configuration's or the
//! test settings'). Before a print the board's settings (`M503`) are read and checked: a test the
//! firmware of the board cannot print as the profile says is not printed.
//!
//! The print goes on while other pages are shown (its state is the console's); STOP (or Esc) is
//! the emergency stop, Cancel stops it before its next line and turns the heaters off. The test
//! printing shows a spinner in its title and in the index; each test can be marked done (kept
//! with the settings of the tests of the machine).

use leptos::prelude::*;
use leptos::task::spawn_local;
use studio_core::catalog::ParamValue;
use studio_core::console::{Report, parse_report};
use studio_core::print_tests::{
    self, BoardCheck, Common, ConfigChange, Current, Feature, Machine, Material, MeshStart, Plan, Profile, Restore, Source,
    TestKind, TestSetup, Variable,
};
use studio_core::settings::gcode_number;
use studio_core::verify::Limits;

use super::verify::machine_key;
use crate::app::{Studio, use_studio};
use crate::console::{self, request, send_all};
use crate::glue;
use crate::pages::{IndexEntry, PageHead, SectionIndex};
use crate::route::Step;
use crate::storage::{self, PrintTests};

const SHORT_MS: u32 = 10_000;

/// A message under an action: (ok, text)
type Note = RwSignal<Option<(bool, String)>>;

/// The state of the page, shared by the sections
#[derive(Clone, Copy)]
struct Ctx {
    studio: Studio,
    /// The settings of the tests (kept in the browser, by machine)
    saved: RwSignal<PrintTests>,
    machine: StoredValue<String>,
    /// The settings of the board (`M503`), read before a print: what a test restores, and what
    /// its outcome is computed from
    report: RwSignal<Option<Report>>,
    /// A result is being applied, or a print prepared
    busy: RwSignal<bool>,
    /// The test whose print is being prepared (its board's settings read): then it streams (see
    /// [Ctx::running])
    preparing: RwSignal<Option<TestKind>>,
    /// The configuration changed: build and flash again
    changed: RwSignal<bool>,
}

impl Ctx {
    fn common(&self) -> Common {
        self.saved.with(|s| s.common.clone().unwrap_or_default())
    }

    fn update_common(&self, f: impl FnOnce(&mut Common)) {
        self.saved.update(|s| {
            let mut common = s.common.clone().unwrap_or_default();
            f(&mut common);
            s.common = Some(common);
        });
        self.store();
    }

    /// The settings of a test: changed by the user, else its defaults for the common settings
    fn setup(&self, kind: TestKind) -> TestSetup {
        self.saved.with(|s| s.setups.get(kind.id()).cloned().unwrap_or_else(|| kind.default_setup(&s.common.clone().unwrap_or_default())))
    }

    fn update_setup(&self, kind: TestKind, f: impl FnOnce(&mut TestSetup, &Common)) {
        let (mut setup, common) = (self.setup(kind), self.common());
        f(&mut setup, &common);
        self.saved.update(|s| {
            s.setups.insert(kind.id().to_string(), setup);
        });
        self.store();
    }

    fn reset_setup(&self, kind: TestKind) {
        self.saved.update(|s| {
            s.setups.remove(kind.id());
        });
        self.store();
    }

    fn store(&self) {
        self.saved.with_untracked(|s| storage::store_print_tests(&self.machine.get_value(), s));
    }

    fn printing(&self) -> bool {
        self.studio.console.printing.with(Option::is_some)
    }

    fn idle(&self) -> bool {
        !self.busy.get() && !self.printing() && self.studio.console.is_open()
    }

    /// The test is being printed (or prepared): it goes on while other pages are shown
    fn running(&self, kind: TestKind) -> bool {
        self.preparing.get() == Some(kind) || self.studio.console.printing.with(|p| p.as_ref().is_some_and(|p| p.tag == kind.id()))
    }

    fn is_done(&self, kind: TestKind) -> bool {
        self.saved.with(|s| s.done.contains(kind.id()))
    }

    /// Marks a test done (or not), kept in the browser
    fn set_done(&self, kind: TestKind, on: bool) {
        self.saved.update(|s| {
            match on {
                true => s.done.insert(kind.id().to_string()),
                false => s.done.remove(kind.id()),
            };
        });
        self.store();
    }

    fn machine(&self) -> Option<Machine> {
        self.studio.with_resolved(Machine::of)
    }

    /// The settings a test restores: the board's (when read), else the build defaults
    fn restore(&self) -> Restore {
        let defaults = self.config();
        self.report.with(|r| match r {
            Some(report) => defaults.with_report(report),
            None => defaults,
        })
    }

    /// The configuration's settings: the build defaults
    fn config(&self) -> Restore {
        self.studio.with_resolved(Restore::of).unwrap_or_default()
    }

    /// The board's own settings, when read
    fn board(&self) -> Option<Restore> {
        self.report.with(|r| r.as_ref().map(Restore::board))
    }

    fn update_profile(&self, f: impl FnOnce(&mut Profile)) {
        self.update_common(|c| f(&mut c.profile));
    }
}

/// The name of a print on the console
fn print_name(kind: TestKind, validation: bool) -> String {
    match validation {
        false => kind.label(),
        true => t!("{test}: validation", test = kind.label()),
    }
}

/// Reads the board's settings (`M503`)
async fn read_board(ctx: Ctx) -> Result<Report, String> {
    let lines = request(ctx.studio, "M503", SHORT_MS).await?;
    let report = parse_report(&lines);
    ctx.report.try_set(Some(report.clone()));
    Ok(report)
}

/// What a print needs, taken when it is asked for: the page may be left meanwhile
struct Job {
    kind: TestKind,
    machine: Machine,
    common: Common,
    setup: TestSetup,
    config: Restore,
    /// `None`: the calibration; else the validation, its value from there
    validation: Option<Source>,
}

/// Prints a test (its calibration, or its validation) after reading the board's settings, unless
/// the firmware of the board lacks what the test needs or the profile takes. `then` runs when it
/// starts
fn print_test(ctx: Ctx, kind: TestKind, validation: Option<Source>, note: Note, then: impl FnOnce() + 'static) {
    if !untrack(|| ctx.idle()) {
        return;
    }
    let job = untrack(|| {
        Some(Job { kind, machine: ctx.machine()?, common: ctx.common(), setup: ctx.setup(kind), config: ctx.config(), validation })
    });
    let Some(job) = job else { return };
    ctx.busy.set(true);
    ctx.preparing.set(Some(kind));
    note.set(None);
    then();
    spawn_local(async move {
        let plan = prepare(ctx, &job).await;
        ctx.busy.try_set(false);
        ctx.preparing.try_set(None);
        let plan = match plan {
            Ok(plan) => plan,
            Err(e) => {
                note.try_set(Some((false, e)));
                return;
            }
        };
        let name = print_name(kind, validation.is_some());
        let result = console::stream(ctx.studio, name, kind.id(), plan.commands(), plan.cancel_commands()).await;
        note.try_set(Some(match result {
            Ok(()) => match validation {
                None => (true, t!("Printed. Let it cool down, look at the results and pick the best one below.")),
                Some(_) => (true, t!("Printed. Let it cool down and look at the result: if it is not right, print the calibration.")),
            },
            Err(e) if e == "cancelled" => (false, t!("Cancelled: the heaters are off and the settings restored.")),
            Err(e) => (false, e),
        }));
    });
}

/// Reads the board's settings and generates the print for its firmware: what the test restores is
/// what the board has, the features of the configuration the board lacks are not sent
async fn prepare(ctx: Ctx, job: &Job) -> Result<Plan, String> {
    let report = read_board(ctx).await?;
    let board = Restore::board(&report);
    let check = print_tests::check_board(&job.machine, &job.common, job.kind, job.validation.is_some(), &board);
    if !check.errors.is_empty() {
        return Err(check.errors.join(" "));
    }
    let restore = job.config.clone().with_report(&report);
    let (m, common) = print_tests::on_board(&job.machine, &job.common, &board);
    match job.validation {
        None => print_tests::plan(&m, &common, &job.setup, &restore),
        Some(source) => {
            let current = print_tests::current(&m, &common, &job.setup, source, &job.config, Some(&board))?;
            print_tests::validation_plan(&m, &common, &job.setup, &current, &restore)
        }
    }
}

/// Clears a failure of a print when the test profile changes: it may not hold any more (a feature
/// the board lacks, left out since)
fn clear_on_profile_change(ctx: Ctx, note: Note) {
    Effect::new(move |previous: Option<Profile>| {
        let profile = ctx.common().profile;
        if previous.is_some_and(|p| p != profile) && note.get_untracked().is_some_and(|(ok, _)| !ok) {
            note.set(None);
        }
        profile
    });
}

/// The board check of a print, when the board's settings were read: errors, then warnings
fn check_view(check: BoardCheck) -> impl IntoView {
    let errors = check.errors.into_iter().map(|e| view! { <p class="field-error small">{e}</p> });
    let warnings = check.warnings.into_iter().map(|w| view! { <p class="small muted">{w}</p> });
    errors.chain(warnings).collect_view()
}

/// How long a print takes, its height and its filament
fn summary_view(plan: &Result<Plan, String>) -> AnyView {
    match plan {
        Ok(p) => view! {
            <p class="small">
                {t!(
                    "About {print} min of printing, plus about {heat} min of heating; {height} mm tall, {filament} m of filament.",
                    print = minutes(p.print_s),
                    heat = minutes(p.heat_s),
                    height = gcode_number((p.height * 10.0).round() / 10.0),
                    filament = gcode_number((p.filament_mm / 100.0).round() / 10.0)
                )}
            </p>
        }
        .into_any(),
        Err(e) => view! { <p class="field-error small">{e.clone()}</p> }.into_any(),
    }
}

/// The build, when it has a feature
fn has(studio: Studio, feature: &str) -> bool {
    studio.with_resolved(|r| r.has_feature(feature)).unwrap_or(false)
}

fn note_view(note: Note) -> impl IntoView {
    move || {
        note.get().map(|(ok, text)| {
            view! { <p class=if ok { "ok small verify-note" } else { "field-error small verify-note" }>{text}</p> }
        })
    }
}

/// Minutes, rounded (at least 1)
fn minutes(s: f64) -> String {
    format!("{}", (s / 60.0).round().max(1.0))
}

#[component]
pub fn TestsPage() -> impl IntoView {
    let studio = use_studio();
    let machine = machine_key(studio);
    let ctx = Ctx {
        studio,
        saved: RwSignal::new(storage::load_print_tests(&machine)),
        machine: StoredValue::new(machine),
        report: RwSignal::new(None),
        busy: RwSignal::new(false),
        preparing: RwSignal::new(None),
        changed: RwSignal::new(false),
    };
    let stop = move || {
        if !studio.console.is_open() {
            return;
        }
        spawn_local(async move {
            let _ = console::emergency_stop(studio).await;
        });
    };
    // Esc: the STOP from the keyboard
    let keys = window_event_listener(leptos::ev::keydown, move |ev| {
        if ev.key() == "Escape" && studio.console.is_open() {
            stop();
        }
    });
    on_cleanup(move || keys.remove());
    let fdm = move || has(studio, "with-e-axis") && has(studio, "with-hot-end");
    let entries = Signal::derive(move || {
        let mut out = Vec::new();
        if fdm() {
            out.push(IndexEntry::new("profile", t!("Test profile"), None));
        }
        out.push(IndexEntry::new("common", t!("Material and printer"), None));
        if fdm() {
            let machine = ctx.machine();
            let profile = ctx.common().profile;
            // Running: a spinner; done: a check; not printable with this machine or profile: a dash
            out.extend(TestKind::ALL.into_iter().map(|k| {
                let badge = match ctx.is_done(k) {
                    true => Some("\u{2713}".to_string()),
                    false => machine.as_ref().is_none_or(|m| m.unavailable(k, &profile).is_some()).then(|| "\u{2013}".to_string()),
                };
                IndexEntry { busy: ctx.running(k), ..IndexEntry::new(k.id(), k.label(), badge) }
            }));
        }
        out.push(IndexEntry::new("console", t!("Console"), None));
        out
    });

    view! {
        <PageHead title=Step::Tests.label()>
        <div class="verify-bar" role="region" aria-label=t!("Safety")>
            <div class="verify-status">
                {move || {
                    if let Some(p) = studio.console.printing.get() {
                        let percent = (p.sent * 100).checked_div(p.total).unwrap_or(0);
                        view! {
                            <span class="verify-running">{t!("Printing {name}: {percent}%", name = p.name.clone(), percent = percent)}</span>
                            <button class="btn btn-small" id="tests-cancel" on:click=move |_| console::cancel_print(studio)>{t!("Cancel")}</button>
                        }
                            .into_any()
                    } else if !studio.console.is_open() {
                        view! { <span class="muted">{t!("Not connected")}</span> }.into_any()
                    } else {
                        view! { <span class="muted">{t!("Ready. STOP (or Esc) stops everything at once.")}</span> }.into_any()
                    }
                }}
            </div>
            <button
                class="btn btn-stop"
                id="tests-stop"
                prop:disabled=move || !studio.console.is_open()
                title=t!("Emergency stop (Esc): motion, heaters, fans and tool off, motors released")
                on:click=move |_| stop()
            >
                {t!("STOP")}
            </button>
            <button
                class="btn btn-disconnect"
                id="tests-disconnect"
                class:btn-connect=move || !studio.console.is_open()
                prop:disabled=move || studio.console.link.with(|l| matches!(l, console::Link::Opening)) || ctx.printing()
                on:click=move |_| {
                    if studio.console.is_open() {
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
            <SectionIndex step=Step::Tests entries=entries />
            <div class="sections">
                <Show when=fdm>
                    <ProfileSection ctx=ctx />
                </Show>
                <CommonSection ctx=ctx />
                <Show
                    when=fdm
                    fallback=|| view! { <p class="muted">{t!("The calibration tests are for 3D printers: the build needs an extruder and a hot-end.")}</p> }
                >
                    {TestKind::ALL.into_iter().enumerate().map(|(i, kind)| view! { <TestSection ctx=ctx kind=kind number=i + 1 /> }).collect_view()}
                </Show>
                <console::ConsolePanel />
            </div>
        </div>
    }
}

/// A number input with its label and unit
fn number_field(
    id: String,
    label: String,
    unit: String,
    step: &'static str,
    get: impl Fn() -> f64 + Send + Sync + 'static,
    set: impl Fn(f64) + 'static,
) -> impl IntoView {
    let input = id.clone();
    view! {
        <label class="tests-field" for=id>
            <span class="tests-field-label">{label}</span>
            <span class="tests-field-input">
                <input
                    class="verify-number"
                    id=input
                    type="number"
                    step=step
                    prop:value=move || gcode_number(get())
                    on:change=move |ev| {
                        if let Ok(v) = event_target_value(&ev).trim().parse::<f64>() {
                            set(v);
                        }
                    }
                />
                <span class="small muted">{unit}</span>
            </span>
        </label>
    }
}

/// The test profile: the features of the firmware the tests take into account, with what the
/// configuration and the board have of each
#[component]
fn ProfileSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let note: Note = RwSignal::new(None);
    let read = move |_| {
        if !ctx.idle() {
            return;
        }
        ctx.busy.set(true);
        note.set(None);
        spawn_local(async move {
            let result = read_board(ctx).await;
            ctx.busy.try_set(false);
            note.try_set(result.err().map(|e| (false, e)));
        });
    };
    let row = move |f: Feature| {
        let has = move || ctx.machine().is_some_and(|m| m.has(f));
        let taken = move || has() && ctx.common().profile.get(f);
        let config = move || match has() {
            true => ctx.config().describe(f).unwrap_or_default(),
            false => t!("Not in this build ({feature})", feature = f.cargo()),
        };
        // What the board has: its setting, nothing (an error when the profile takes it), or not read
        let board = move || match ctx.board() {
            None => view! { <span class="muted">{t!("Not read")}</span> }.into_any(),
            Some(b) => match b.describe(f) {
                Some(text) => view! { <span>{text}</span> }.into_any(),
                None => view! {
                    <span class:field-error=taken class:muted=move || !taken()>{t!("Its firmware lacks it")}</span>
                }
                .into_any(),
            },
        };
        view! {
            <tr>
                <td>
                    <label class="tests-check">
                        <input
                            type="checkbox"
                            id=format!("tests-profile-{}", f.id())
                            prop:checked=taken
                            prop:disabled=move || !has() || ctx.printing()
                            on:change=move |ev| {
                                let on = event_target_checked(&ev);
                                ctx.update_profile(|p| p.set(f, on));
                            }
                        />
                        {f.label()}
                    </label>
                    <div class="small muted">{f.help()}</div>
                </td>
                <td class="small">{config}</td>
                <td class="small">{board}</td>
            </tr>
        }
    };
    // The layer fan: not a setting the board reports (M503), the one of the test settings
    let has_fan = move || ctx.machine().is_some_and(|m| m.fan);
    let fan_row = view! {
        <tr>
            <td>
                <label class="tests-check">
                    <input
                        type="checkbox"
                        id="tests-profile-layer-fan"
                        prop:checked=move || has_fan() && ctx.common().profile.layer_fan
                        prop:disabled=move || !has_fan() || ctx.printing()
                        on:change=move |ev| {
                            let on = event_target_checked(&ev);
                            ctx.update_profile(|p| p.layer_fan = on);
                        }
                    />
                    {t!("Layer fan")}
                </label>
                <div class="small muted">
                    {t!("On: the fan of the test settings from the second layer (M106), and at full speed over the bridges, as a slicer's. Off: the tests print without it (M107).")}
                </div>
            </td>
            <td class="small">
                {move || match has_fan() {
                    true => t!("{fan}% from the second layer (Material and printer)", fan = gcode_number(ctx.common().fan)),
                    false => t!("Not in this build ({feature})", feature = "with-fan-layer"),
                }}
            </td>
            <td class="small muted">{t!("Not reported (M503)")}</td>
        </tr>
    };
    view! {
        <section class="panel verify-section" id="section-profile" data-spy>
            <header class="panel-head">
                <h2>{t!("Test profile")}</h2>
            </header>
            <div class="panel-body">
                <p class="muted small intro">
                    {t!("The features of the firmware the tests take into account, and the layer fan. Taken, a feature prints as the board has it; left out, the test turns it off for the print and restores it after it, or does without it. Before each print the board's settings (M503) are read: a test is not printed when the firmware of the board lacks what it takes.")}
                </p>
                <table class="verify-table tests-profile">
                    <thead>
                        <tr>
                            <th>{t!("Taken into account")}</th>
                            <th>{t!("Configuration")}</th>
                            <th>{t!("Board")}</th>
                        </tr>
                    </thead>
                    <tbody>{Feature::ALL.into_iter().map(row).collect_view()}{fan_row}</tbody>
                </table>
                <div class="row-actions">
                    <button class="btn btn-small" id="tests-read-board" prop:disabled=move || !ctx.idle() on:click=read>
                        {t!("Read the board's settings (M503)")}
                    </button>
                    <button class="btn btn-small" prop:disabled=move || ctx.printing() on:click=move |_| ctx.update_profile(|p| *p = Profile::default())>
                        {t!("Take everything")}
                    </button>
                    <button class="btn btn-small" prop:disabled=move || ctx.printing() on:click=move |_| ctx.update_profile(|p| *p = Profile::NONE)>
                        {t!("Leave everything out")}
                    </button>
                </div>
                {note_view(note)}
                {move || (!studio.console.is_open()).then(|| view! {
                    <p class="small muted">{t!("Connect to the board to read its settings: each print reads them again before it starts.")}</p>
                })}
            </div>
        </section>
    }
}

#[component]
fn CommonSection(ctx: Ctx) -> impl IntoView {
    let studio = ctx.studio;
    let common = move || ctx.common();
    let machine = move || ctx.machine();
    let hot_bed = move || machine().is_some_and(|m| m.hot_bed);
    let chamber = move || machine().is_some_and(|m| m.chamber);
    let extruders = move || machine().map_or(1, |m| m.extruders);
    let fan = move || machine().is_some_and(|m| m.fan);
    // The firmware's retractions, as the profile takes them: else E moves of the test settings
    let firmware_retraction = move || machine().is_some_and(|m| m.uses(Feature::FirmwareRetraction, &common().profile));
    let mesh = move || machine().is_some_and(|m| m.mesh);
    let field = move |id: &'static str, label: String, unit: &'static str, step: &'static str, get: fn(&Common) -> f64, set: fn(&mut Common, f64)| {
        number_field(format!("tests-{id}"), label, unit.to_string(), step, move || get(&ctx.common()), move |v| ctx.update_common(|c| set(c, v)))
    };
    let mesh_label = |m: MeshStart| match m {
        MeshStart::Off => t!("The bed as it is"),
        MeshStart::Stored => t!("The stored mesh (M420 S1)"),
        MeshStart::Probe => t!("Probe a new mesh (G29)"),
    };
    view! {
        <section class="panel verify-section" id="section-common" data-spy>
            <header class="panel-head">
                <h2>{t!("Material and printer")}</h2>
            </header>
            <div class="panel-body">
                <p class="muted small intro">
                    {t!("The settings every test shares. Each test prints a row of results from the front left one (marked with a small square in front of it), each with a value of what it calibrates, after a prime line along the front edge. Clean the bed, load the filament and stay by the printer.")}
                </p>
                <div class="row-actions tests-material">
                    <label for="tests-material">{t!("Material")}</label>
                    <select id="tests-material" on:change=move |ev| {
                        if let Some(m) = Material::from_id(&event_target_value(&ev)) {
                            ctx.update_common(|c| c.set_material(m));
                        }
                    }>
                        {Material::ALL
                            .into_iter()
                            .map(|m| view! { <option value=m.id() prop:selected=move || common().material == m>{m.label()}</option> })
                            .collect_view()}
                    </select>
                    <label class="tests-check">
                        <input type="checkbox" prop:checked=move || common().bowden on:change=move |ev| {
                            let on = event_target_checked(&ev);
                            ctx.update_common(|c| c.bowden = on);
                        } />
                        {t!("Bowden extruder")}
                    </label>
                    // Shown as well with an extruder the build does not have any more, to pick another
                    {move || (extruders() > 1 || common().extruder > 0).then(|| view! {
                        <label for="tests-extruder">{t!("Extruder")}</label>
                        <select id="tests-extruder" on:change=move |ev| {
                            if let Ok(n) = event_target_value(&ev).parse::<usize>() {
                                ctx.update_common(|c| c.extruder = n);
                            }
                        }>
                            {(0..extruders().max(common().extruder + 1))
                                .map(|n| view! { <option value=n.to_string() prop:selected=move || common().extruder == n>{format!("T{n}")}</option> })
                                .collect_view()}
                        </select>
                    })}
                    <button class="btn btn-small" on:click=move |_| {
                        let (material, profile) = (ctx.common().material, ctx.common().profile);
                        ctx.update_common(|c| *c = Common { profile, ..Common::for_material(material) });
                    }>{t!("Defaults")}</button>
                </div>
                <div class="tests-fields">
                    {field("nozzle", t!("Nozzle"), "mm", "0.05", |c| c.nozzle, |c, v| c.nozzle = v)}
                    {field("filament", t!("Filament"), "mm", "0.05", |c| c.filament, |c, v| c.filament = v)}
                    {field("hot-end", t!("Hot-end"), "\u{b0}C", "5", |c| c.hot_end, |c, v| c.hot_end = v)}
                    {move || hot_bed().then(|| field("bed", t!("Bed"), "\u{b0}C", "5", |c| c.bed, |c, v| c.bed = v))}
                    {move || chamber().then(|| field("chamber", t!("Chamber"), "\u{b0}C", "5", |c| c.chamber, |c, v| c.chamber = v))}
                    {field("layer", t!("Layer height"), "mm", "0.02", |c| c.layer, |c, v| c.layer = v)}
                    {field("width", t!("Line width"), "mm", "0.01", |c| c.width, |c, v| c.width = v)}
                    {field("speed", t!("Print speed"), "mm/s", "5", |c| c.speed, |c, v| c.speed = v)}
                    {field("first-speed", t!("First layer speed"), "mm/s", "5", |c| c.first_layer_speed, |c, v| c.first_layer_speed = v)}
                    {field("travel", t!("Travel speed"), "mm/s", "10", |c| c.travel, |c, v| c.travel = v)}
                    {move || fan().then(|| field("fan", t!("Layer fan"), "%", "10", |c| c.fan, |c, v| c.fan = v))}
                    {move || (!firmware_retraction()).then(|| view! {
                        {field("retract", t!("Retraction"), "mm", "0.1", |c| c.retract, |c, v| c.retract = v)}
                        {field("retract-speed", t!("Retraction speed"), "mm/s", "5", |c| c.retract_speed, |c, v| c.retract_speed = v)}
                    })}
                </div>
                {move || firmware_retraction().then(|| view! {
                    <p class="small muted">{t!("The retractions are the firmware's (G10/G11), with the length and speed the board has (M207): the retraction test varies them.")}</p>
                })}
                {move || mesh().then(|| view! {
                    <div class="row-actions tests-material">
                        <label for="tests-mesh">{t!("Bed leveling")}</label>
                        <select id="tests-mesh" on:change=move |ev| {
                            let m = match event_target_value(&ev).as_str() {
                                "stored" => MeshStart::Stored,
                                "probe" => MeshStart::Probe,
                                _ => MeshStart::Off,
                            };
                            ctx.update_common(|c| c.mesh = m);
                        }>
                            {[(MeshStart::Off, "off"), (MeshStart::Stored, "stored"), (MeshStart::Probe, "probe")]
                                .into_iter()
                                .map(|(m, id)| view! { <option value=id prop:selected=move || common().mesh == m>{mesh_label(m)}</option> })
                                .collect_view()}
                        </select>
                    </div>
                })}
                {move || common().check(&machine().map_or(Limits::DEFAULT, |m| m.limits)).err().map(|e| view! { <p class="field-error small">{e}</p> })}
                {move || ctx.changed.get().then(|| view! {
                    <p class="small ok">{t!("The configuration changed: build and flash again to keep it in the firmware.")}</p>
                })}
                {move || (!studio.console.is_open()).then(|| view! {
                    <p class="small muted">{t!("Connect to the board (the button above) to print. Without it, download the G-code and print it from the SD card.")}</p>
                })}
            </div>
        </section>
    }
}

/// Applies a change to the configuration (the next build)
fn apply_config(ctx: Ctx, change: &ConfigChange) {
    match change {
        ConfigChange::Scalar(name, value) => ctx.studio.update_spec(|s| {
            s.overrides.insert(name.to_string(), ParamValue::Scalar(gcode_number(*value)));
        }),
        ConfigChange::Axis(name, axis, value) => ctx.studio.update_spec(|s| {
            let mut values = match s.overrides.remove(*name) {
                Some(ParamValue::Vector(v)) => v,
                _ => Default::default(),
            };
            values.insert(axis.to_string(), gcode_number(*value));
            s.overrides.insert(name.to_string(), ParamValue::Vector(values));
        }),
    }
    ctx.changed.set(true);
}

#[component]
fn TestSection(ctx: Ctx, kind: TestKind, number: usize) -> impl IntoView {
    let studio = ctx.studio;
    let note: Note = RwSignal::new(None);
    clear_on_profile_change(ctx, note);
    let best = RwSignal::new(None::<usize>);
    let setup = move || ctx.setup(kind);
    // Why the calibration (or the validation) cannot be printed, if it cannot
    let unavailable = move || ctx.machine().map_or_else(|| Some(t!("The configuration is not complete.")), |m| m.unavailable(kind, &ctx.common().profile));
    let validation_unavailable =
        move || ctx.machine().map_or_else(|| Some(t!("The configuration is not complete.")), |m| m.validation_unavailable(kind, &ctx.common().profile));
    let plan = Memo::new(move |_| -> Result<Plan, String> {
        let m = ctx.machine().ok_or_else(|| t!("The configuration is not complete."))?;
        print_tests::plan(&m, &ctx.common(), &ctx.setup(kind), &ctx.restore())
    });
    let this_printing =
        move || studio.console.printing.with(|p| p.as_ref().is_some_and(|p| p.name == print_name(kind, false) || p.name == print_name(kind, true)));
    let unit = move || setup().variable.unit();
    let print = move |_| print_test(ctx, kind, None, note, move || best.set(None));
    let download = move |_| {
        if let Ok(p) = plan.get_untracked() {
            glue::download_text(&print_tests::file_name(&ctx.setup(kind)), &p.gcode);
        }
    };
    // What the board's firmware says, when read
    let board_check = move |validation: bool| {
        let m = ctx.machine()?;
        let board = ctx.board()?;
        Some(print_tests::check_board(&m, &ctx.common(), kind, validation, &board))
    };
    let field = move |id: &'static str, label: String, unit: String, step: &'static str, get: fn(&TestSetup) -> f64, set: fn(&mut TestSetup, f64)| {
        number_field(format!("tests-{}-{id}", kind.id()), label, unit, step, move || get(&ctx.setup(kind)), move |v| ctx.update_setup(kind, |s, _| set(s, v)))
    };
    let series = move || {
        let s = setup();
        let step = match s.variable {
            Variable::PaK => "0.005",
            Variable::ZOffset => "0.01",
            Variable::RetractLength => "0.1",
            _ => "1",
        };
        let unit = s.variable.unit().to_string();
        view! {
            {field("start", t!("From"), unit.clone(), step, |s| s.series.start, |s, v| s.series.start = v)}
            {field("step", t!("Step"), unit, step, |s| s.series.step, |s, v| s.series.step = v)}
            {field("count", t!("Results"), String::new(), "1", |s| s.series.count as f64, |s, v| s.series.count = v.round().clamp(0.0, 99.0) as usize)}
            {kind.has_layers().then(|| field("layers", kind.layers_label(), String::new(), "1", |s| s.layers as f64, |s, v| s.layers = v.round().clamp(0.0, 999.0) as usize))}
            {kind.speed_label().map(|label| field("speed", label, "mm/s".to_string(), "5", |s| s.speed, |s, v| s.speed = v))}
        }
    };
    let outcome = move || {
        let i = best.get()?;
        let s = setup();
        let value = s.series.values().get(i).copied()?;
        let m = ctx.machine()?;
        Some((i, value, print_tests::outcome(&m, &ctx.common(), &s, value, &ctx.restore())))
    };
    let apply_note: Note = RwSignal::new(None);
    let apply = move |commands: Vec<String>| {
        if !ctx.idle() {
            return;
        }
        ctx.busy.set(true);
        apply_note.set(None);
        spawn_local(async move {
            let result = send_all(studio, &commands, SHORT_MS).await;
            ctx.busy.try_set(false);
            apply_note.try_set(Some(match result {
                Ok(_) => (true, t!("Applied on the board: {commands}.", commands = commands.join(", "))),
                Err(e) => (false, e),
            }));
        });
    };
    let values = move || {
        let s = setup();
        let unit = s.variable.unit();
        s.series.values().into_iter().map(|v| format!("{} {unit}", gcode_number(v))).collect::<Vec<_>>().join(", ")
    };
    let variable_picker = (kind.variables().len() > 1).then(|| {
        view! {
            <div class="row-actions tests-material">
                <label for=format!("tests-{}-variable", kind.id())>{t!("Vary")}</label>
                <select id=format!("tests-{}-variable", kind.id()) prop:disabled=this_printing on:change=move |ev| {
                    let id = event_target_value(&ev);
                    if let Some(v) = kind.variables().iter().find(|v| v.id() == id) {
                        let v = *v;
                        ctx.update_setup(kind, |s, common| {
                            s.variable = v;
                            s.series = v.default_series(common);
                        });
                        best.set(None);
                    }
                }>
                    {kind.variables()
                        .iter()
                        .map(|v| {
                            let v = *v;
                            view! { <option value=v.id() prop:selected=move || setup().variable == v>{v.label()}</option> }
                        })
                        .collect_view()}
                </select>
            </div>
        }
    });

    view! {
        <section class="panel verify-section" class:verify-section-done=move || ctx.is_done(kind) id=format!("section-{}", kind.id()) data-spy>
            <header class="panel-head">
                <h2>
                    {format!("{number}. {}", kind.label())}
                    {move || ctx.running(kind).then(|| view! { <span class="spinner" role="status" aria-label=t!("Running")></span> })}
                </h2>
                <label class="verify-done-check" title=t!("Mark it done when you finish it: it shows what is left")>
                    <input
                        type="checkbox"
                        id=format!("tests-done-{}", kind.id())
                        prop:checked=move || ctx.is_done(kind)
                        on:change=move |ev| ctx.set_done(kind, event_target_checked(&ev))
                    />
                    {t!("Done")}
                </label>
            </header>
            <div class="panel-body">
                <p class="muted small intro">{kind.description()}</p>
                {variable_picker}
                <Show
                    when=move || unavailable().is_none()
                    fallback=move || view! { <p class="field-error small">{unavailable()}</p> }
                >
                    <div class="tests-fields">{series}</div>
                    <p class="small">
                        <span class="muted">{move || setup().variable.label()}": "</span>
                        {values}
                    </p>
                    {move || plan.with(summary_view)}
                    {move || board_check(false).map(check_view)}
                    {move || {
                        let m = ctx.machine()?;
                        plan.with(|p| p.as_ref().ok().map(|p| preview(&m, p, kind)))
                    }}
                    <div class="row-actions">
                        <button
                            class="btn btn-primary"
                            id=format!("tests-{}-print", kind.id())
                            prop:disabled=move || !ctx.idle() || plan.with(Result::is_err)
                            on:click=print
                        >
                            {t!("Print the calibration")}
                        </button>
                        <button class="btn" prop:disabled=move || plan.with(Result::is_err) on:click=download>{t!("Download the G-code")}</button>
                        <button class="btn" prop:disabled=this_printing on:click=move |_| {
                            ctx.reset_setup(kind);
                            best.set(None);
                        }>{t!("Defaults")}</button>
                        {move || this_printing().then(|| view! {
                            <button class="btn" on:click=move |_| console::cancel_print(studio)>{t!("Cancel")}</button>
                        })}
                    </div>
                    {move || studio.console.printing.get().filter(|p| p.name == print_name(kind, false)).map(|p| view! {
                        <progress class="tests-progress" max=p.total.to_string() value=p.sent.to_string()></progress>
                    })}
                    {note_view(note)}
                    <div class="tests-outcome">
                        <div class="row-actions tests-material">
                            <label for=format!("tests-{}-best", kind.id())>{t!("The best result")}</label>
                            <select id=format!("tests-{}-best", kind.id()) on:change=move |ev| {
                                best.set(event_target_value(&ev).parse::<usize>().ok());
                                apply_note.set(None);
                            }>
                                <option value="" prop:selected=move || best.get().is_none()>{"\u{2014}"}</option>
                                {move || {
                                    let s = setup();
                                    s.series
                                        .values()
                                        .into_iter()
                                        .enumerate()
                                        .map(|(i, v)| view! {
                                            <option value=i.to_string() prop:selected=move || best.get() == Some(i)>
                                                {format!("{}: {} {}", i + 1, gcode_number(v), unit())}
                                            </option>
                                        })
                                        .collect_view()
                                }}
                            </select>
                        </div>
                        {move || outcome().map(|(i, value, o)| {
                            let commands = o.commands.clone();
                            let shown = o.commands.join(" \u{b7} ");
                            let config = o.config.clone();
                            view! {
                                <p class="small">
                                    {t!("Result {n}: {value} {unit}.", n = i + 1, value = gcode_number(value), unit = unit())}
                                    " "
                                    {o.slicer.clone()}
                                </p>
                                <div class="row-actions">
                                    {(!commands.is_empty()).then(|| {
                                        let commands = commands.clone();
                                        view! {
                                            <button class="btn btn-primary" prop:disabled=move || !ctx.idle() on:click=move |_| apply(commands.clone())>
                                                {t!("Apply on the board ({commands})", commands = shown.clone())}
                                            </button>
                                        }
                                    })}
                                    {config.map(|change| {
                                        let label = match &change {
                                            ConfigChange::Scalar(name, v) => format!("{name} = {}", gcode_number(*v)),
                                            ConfigChange::Axis(name, axis, v) => format!("{name}.{axis} = {}", gcode_number(*v)),
                                        };
                                        view! {
                                            <button class="btn" on:click=move |_| apply_config(ctx, &change)>
                                                {t!("Also in the configuration ({change})", change = label.clone())}
                                            </button>
                                        }
                                    })}
                                </div>
                            }
                        })}
                        {note_view(apply_note)}
                    </div>
                </Show>
                <ValidationBlock ctx=ctx kind=kind hidden=Signal::derive(move || unavailable().is_some() && unavailable() == validation_unavailable()) />
            </div>
        </section>
    }
}

/// The validation of a test: a single result at the current value of what it calibrates (the
/// board's, the configuration's or the test settings'), to check it
#[component]
fn ValidationBlock(ctx: Ctx, kind: TestKind, #[prop(into)] hidden: Signal<bool>) -> impl IntoView {
    let studio = ctx.studio;
    let note: Note = RwSignal::new(None);
    clear_on_profile_change(ctx, note);
    let source = RwSignal::new(Source::Board);
    let unavailable =
        move || ctx.machine().map_or_else(|| Some(t!("The configuration is not complete.")), |m| m.validation_unavailable(kind, &ctx.common().profile));
    let sources = move || ctx.machine().map_or(&[][..], |m| print_tests::sources(&m, &ctx.common(), &ctx.setup(kind)));
    let current = Memo::new(move |_| -> Result<Current, String> {
        let m = ctx.machine().ok_or_else(|| t!("The configuration is not complete."))?;
        let board = ctx.board();
        print_tests::current(&m, &ctx.common(), &ctx.setup(kind), source.get(), &ctx.config(), board.as_ref())
    });
    let plan = Memo::new(move |_| -> Result<Plan, String> {
        let m = ctx.machine().ok_or_else(|| t!("The configuration is not complete."))?;
        let current = current.get()?;
        print_tests::validation_plan(&m, &ctx.common(), &ctx.setup(kind), &current, &ctx.restore())
    });
    let this_printing = move || studio.console.printing.with(|p| p.as_ref().is_some_and(|p| p.name == print_name(kind, true)));
    // The board's value, not read yet: the print reads it
    let unread = move || {
        let sources = sources();
        let effective = if sources.contains(&source.get()) { Some(source.get()) } else { sources.first().copied() };
        effective == Some(Source::Board) && ctx.board().is_none() && current.with(Result::is_err)
    };
    let print = move |_| print_test(ctx, kind, Some(source.get_untracked()), note, || ());
    let download = move |_| {
        if let Ok(p) = plan.get_untracked() {
            glue::download_text(&print_tests::validation_file_name(kind), &p.gcode);
        }
    };
    // What it prints: the value, and where it comes from
    let what = move || {
        if unread() {
            return view! { <p class="small muted">{t!("The board's setting, read when printing (or now: Read the board's settings, above).")}</p> }.into_any();
        }
        current.with(|c| match c {
            Ok(c) => {
                let s = ctx.setup(kind);
                let value = match (s.variable, c.held) {
                    (Variable::RetractLength, Some(speed)) => t!("{length} mm at {speed} mm/s", length = gcode_number(c.value), speed = gcode_number(speed)),
                    (Variable::RetractSpeed, Some(length)) => t!("{length} mm at {speed} mm/s", length = gcode_number(length), speed = gcode_number(c.value)),
                    (variable, _) => format!("{} {}", gcode_number(c.value), variable.unit()),
                };
                let from = match c.source {
                    Some(Source::Board) => t!("the board"),
                    Some(Source::Configuration) => t!("the configuration"),
                    None => t!("the test settings"),
                };
                view! { <p class="small">{t!("A single result at {value}, from {from}.", value = value, from = from)}</p> }.into_any()
            }
            Err(e) => view! { <p class="field-error small">{e.clone()}</p> }.into_any(),
        })
    };
    // The errors of the board for the validation the calibration's check does not show
    let board_errors = move || {
        let m = ctx.machine()?;
        let board = ctx.board()?;
        let common = ctx.common();
        let calibration = print_tests::check_board(&m, &common, kind, false, &board);
        let mut check = print_tests::check_board(&m, &common, kind, true, &board);
        check.errors.retain(|e| !calibration.errors.contains(e));
        check.warnings.clear();
        Some(check_view(check))
    };
    view! {
        <Show when=move || !hidden.get()>
            <div class="tests-validation" id=format!("tests-{}-validation", kind.id())>
                <h3>{t!("Validation: a single result")}</h3>
                <p class="small muted">
                    {t!("Prints one result with the current setting, to check it: the board's or the configuration's, or the one of the test settings when the firmware has no such setting.")}
                </p>
                {move || match unavailable() {
                    Some(why) => view! { <p class="field-error small">{why}</p> }.into_any(),
                    None => view! {
                        {move || (sources().len() > 1).then(|| view! {
                            <div class="row-actions tests-material">
                                <label for=format!("tests-{}-source", kind.id())>{t!("Setting")}</label>
                                <select id=format!("tests-{}-source", kind.id()) prop:disabled=this_printing on:change=move |ev| {
                                    if let Some(s) = Source::from_id(&event_target_value(&ev)) {
                                        source.set(s);
                                    }
                                }>
                                    {sources()
                                        .iter()
                                        .map(|s| {
                                            let s = *s;
                                            view! { <option value=s.id() prop:selected=move || source.get() == s>{s.label()}</option> }
                                        })
                                        .collect_view()}
                                </select>
                            </div>
                        })}
                        {what}
                        {move || current.with(Result::is_ok).then(|| plan.with(summary_view))}
                        {board_errors}
                        <div class="row-actions">
                            <button
                                class="btn btn-primary"
                                id=format!("tests-{}-validate", kind.id())
                                prop:disabled=move || !ctx.idle() || (plan.with(Result::is_err) && !unread())
                                on:click=print
                            >
                                {t!("Print one result")}
                            </button>
                            <button class="btn" prop:disabled=move || plan.with(Result::is_err) on:click=download>{t!("Download the G-code")}</button>
                            {move || this_printing().then(|| view! {
                                <button class="btn" on:click=move |_| console::cancel_print(studio)>{t!("Cancel")}</button>
                            })}
                        </div>
                        {move || studio.console.printing.get().filter(|p| p.name == print_name(kind, true)).map(|p| view! {
                            <progress class="tests-progress" max=p.total.to_string() value=p.sent.to_string()></progress>
                        })}
                        {note_view(note)}
                    }
                    .into_any(),
                }}
            </div>
        </Show>
    }
}

/// The bed seen from above (the front at the bottom): the prime line and the results, each with
/// its value, the first one marked
fn preview(m: &Machine, plan: &Plan, kind: TestKind) -> AnyView {
    let (x0, y1) = (m.min[0], m.max[1]);
    let (w, h) = ((m.max[0] - m.min[0]).max(1.0), (m.max[1] - m.min[1]).max(1.0));
    let font = (w.min(h) / 36.0).max(2.0);
    let sx = move |x: f64| x - x0;
    let sy = move |y: f64| y1 - y;
    let n = |v: f64| format!("{:.2}", v);
    let [p0, p1] = plan.prime;
    let tower = plan.results.first().is_some_and(|s| s.z.is_some());
    let results = if tower { plan.results.iter().take(1).cloned().collect::<Vec<_>>() } else { plan.results.clone() };
    let tower_label = tower.then(|| {
        let values: Vec<String> = plan.results.iter().map(|s| gcode_number(s.value)).collect();
        t!("From the bottom: {values}", values = values.join(", "))
    });
    let shapes = results
        .into_iter()
        .map(|s| {
            let label = tower_label.clone().unwrap_or_else(|| gcode_number(s.value));
            let (cx, top) = ((sx(s.min[0]) + sx(s.max[0])) / 2.0, sy(s.max[1]));
            view! {
                <g>
                    <rect
                        class=if s.index == 0 { "tests-result tests-first" } else { "tests-result" }
                        x=n(sx(s.min[0]))
                        y=n(top)
                        width=n(s.max[0] - s.min[0])
                        height=n(s.max[1] - s.min[1])
                    ></rect>
                    <text class="tests-label" x=n(cx) y=n(top - font * 0.3) font-size=n(font) text-anchor="middle">{label}</text>
                </g>
            }
        })
        .collect_view();
    view! {
        <svg class="tests-preview" viewBox=format!("0 0 {} {}", n(w), n(h)) role="img" aria-label=t!("{test}: the bed seen from above", test = kind.label())>
            <rect class="tests-bed" x="0" y="0" width=n(w) height=n(h)></rect>
            <rect class="tests-prime" x=n(sx(p0[0])) y=n(sy(p1[1])) width=n(p1[0] - p0[0]) height=n((p1[1] - p0[1]).max(0.8))></rect>
            {shapes}
        </svg>
    }
    .into_any()
}
