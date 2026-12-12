//! The board console (phase 6): a running printhor over Web Serial. It tells what runs on the
//! board (`M115`) and whether that fits the configuration, applies the runtime settings of the
//! configuration and saves them (`M500`), checks them against what the board reports (`M503`), and
//! offers a free G-code console.
//!
//! The protocol helpers are in `studio_core::console`; the port itself in `js/glue.js` (one
//! command at a time, each waiting for its `ok`). Chromium browsers only: the others get the
//! settings script and the baud rate for a terminal program.

use leptos::prelude::*;
use leptos::task::spawn_local;
use studio_core::console::{
    Check, CheckStatus, ConsolePort, FirmwareInfo, Fit, Reply, classify, console_ports, failure, fit, parse_m115, parse_report,
    script_commands, verify,
};
use studio_core::catalog::UsbDevice;
use studio_core::settings::{SettingsScope, gcode_number, settings_gcode};

use crate::app::{Studio, use_studio};
use crate::glue;

/// Lines kept in the console view
const MAX_LINES: usize = 5_000;
/// Waits for an `ok`, restarted by every line received (homing, heating report while they run)
const IDENTIFY_TIMEOUT_MS: u32 = 5_000;
const SETTING_TIMEOUT_MS: u32 = 30_000;
const CONSOLE_TIMEOUT_MS: u32 = 120_000;
/// A line of a print: a heating (`M190`, `M109`) or a bed probing (`G29`) takes minutes
const STREAM_TIMEOUT_MS: u32 = 600_000;
/// The commands after a cancelled print
const SHORT_TIMEOUT_MS: u32 = 10_000;

#[derive(Clone, Debug, PartialEq)]
pub enum Link {
    Closed,
    Opening,
    /// Open, with the port's description
    Open(String),
    /// Closed by an error (cable out, board reset), or could not open
    Lost(String),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LineKind {
    Sent,
    Received,
    Ok,
    Error,
    /// A note of the app (not from the board)
    Note,
}

#[derive(Clone, Debug)]
pub struct Line {
    /// Increasing: the key of the line in the view (the oldest lines go at the cap)
    pub id: u64,
    pub kind: LineKind,
    pub text: String,
}

/// The console's state, part of [Studio] (signals: cheap to copy)
#[derive(Clone, Copy)]
pub struct Console {
    pub link: RwSignal<Link>,
    pub log: RwSignal<Vec<Line>>,
    pub firmware: RwSignal<Option<FirmwareInfo>>,
    /// What a sequence is doing now (`Applying 3/7: M201 …`)
    pub task: RwSignal<Option<String>>,
    /// The result of the last check against `M503`
    pub checks: RwSignal<Option<Vec<Check>>>,
    /// Which commands of the last settings run failed
    pub failures: RwSignal<Vec<String>>,
    /// Every serial port in the picker, not only printhor's USB device
    pub any_port: RwSignal<bool>,
    /// The port of the last connection, taken again without the picker (its description)
    pub remembered: RwSignal<Option<String>>,
    pub baud: RwSignal<u32>,
    /// Only the settings the configuration changes
    pub only_changed: RwSignal<bool>,
    history: StoredValue<Vec<String>>,
    /// Where the up/down keys are in the history
    history_at: StoredValue<usize>,
    next_id: StoredValue<u64>,
    /// A print is streamed: its lines and their `ok` are not logged (thousands of them)
    quiet: StoredValue<bool>,
    /// The print being streamed (it goes on while other pages are shown)
    pub printing: RwSignal<Option<PrintJob>>,
    /// Stop the print (see [cancel_print])
    cancel: StoredValue<Halt>,
    /// A stop (STOP, Cancel) realigns the replies: the commands wait meanwhile (one sent would get
    /// the late reply of another, or none)
    stopping: StoredValue<bool>,
}

/// A print streamed to the board
#[derive(Clone, Debug, PartialEq)]
pub struct PrintJob {
    pub name: String,
    /// What streams it (the id of a calibration test): who shows it running
    pub tag: String,
    pub sent: usize,
    pub total: usize,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Halt {
    No,
    /// Stop it, and send its cancel commands
    Cancel,
    /// The emergency stop: nothing else is sent
    Stopped,
}

impl Console {
    pub fn new() -> Self {
        Console {
            link: RwSignal::new(Link::Closed),
            log: RwSignal::new(Vec::new()),
            firmware: RwSignal::new(None),
            task: RwSignal::new(None),
            checks: RwSignal::new(None),
            failures: RwSignal::new(Vec::new()),
            any_port: RwSignal::new(false),
            remembered: RwSignal::new(None),
            baud: RwSignal::new(0),
            only_changed: RwSignal::new(false),
            history: StoredValue::new(Vec::new()),
            history_at: StoredValue::new(0),
            next_id: StoredValue::new(0),
            quiet: StoredValue::new(false),
            printing: RwSignal::new(None),
            cancel: StoredValue::new(Halt::No),
            stopping: StoredValue::new(false),
        }
    }

    pub fn is_open(&self) -> bool {
        self.link.with(|l| matches!(l, Link::Open(_)))
    }

    pub fn is_busy(&self) -> bool {
        self.busy_reason().is_some()
    }

    /// Why the board cannot take another command now, if it cannot: what runs (the tooltip of a
    /// control that waits for it)
    pub fn busy_reason(&self) -> Option<String> {
        self.printing_reason().or_else(|| self.task.get().map(|task| t!("Busy: {task}. Wait until it ends.", task = task)))
    }

    /// Why a print, or another command, cannot start now, if it cannot: a print runs
    pub fn printing_reason(&self) -> Option<String> {
        self.printing.with(|p| p.as_ref().map(|p| t!("Printing {name}: wait until it ends, or cancel it.", name = p.name.clone())))
    }

    /// Why the connection cannot be opened or closed now, if it cannot: it is opening
    pub fn opening_reason(&self) -> Option<String> {
        self.link.with(|l| matches!(l, Link::Opening)).then(|| t!("Wait: the connection is opening."))
    }

    /// Why nothing can be sent to the board, if it cannot: it is not connected
    pub fn closed_reason(&self) -> Option<String> {
        (!self.is_open()).then(|| t!("Not connected: connect to the board first."))
    }

    fn push(&self, kind: LineKind, text: impl Into<String>) {
        let text = text.into();
        let id = self.next_id.get_value();
        self.next_id.set_value(id + 1);
        self.log.update(|log| {
            if log.len() >= MAX_LINES {
                log.drain(..MAX_LINES / 10);
            }
            log.push(Line { id, kind, text });
        });
    }

    /// Sends a command (logged) and waits for its reply
    async fn command(&self, text: &str, timeout_ms: u32) -> Result<Vec<String>, String> {
        self.push(LineKind::Sent, text);
        let result = glue::serial_command(text, timeout_ms).await;
        if let Err(error) = &result {
            self.push(LineKind::Note, format!("{text}: {error}"));
        }
        result
    }
}

/// The guided tests of Verify and adjust: a command and its reply (the `ok` line too when it
/// carries data, as `M105`), logged in the console
pub async fn request(studio: Studio, text: &str, timeout_ms: u32) -> Result<Vec<String>, String> {
    if !studio.console.is_open() {
        return Err(t!("The board is not connected"));
    }
    if studio.console.printing.with_untracked(Option::is_some) {
        return Err(t!("A print is running"));
    }
    // What an action sends after a stop cut it (its settings back) waits until the replies are in
    // step again: it gets its own reply
    while studio.console.stopping.get_value() {
        glue::sleep(50).await;
    }
    studio.console.command(text, timeout_ms).await
}

/// Several commands in a row; stops at the first that fails (an `Error`/`!!` reply, or a value it
/// refused: `echo:?…`, followed by `ok`)
pub async fn send_all(studio: Studio, commands: &[String], timeout_ms: u32) -> Result<Vec<String>, String> {
    let mut out = Vec::new();
    for command in commands {
        let lines = request(studio, command, timeout_ms).await?;
        if let Some(error) = failure(&lines) {
            return Err(format!("{command}: {error}"));
        }
        out.extend(lines);
    }
    Ok(out)
}

/// Streams a print: a line at a time, each after the `ok` of the last (printhor plans the moves
/// meanwhile), without logging the lines nor their `ok` (what else the board says is). Its progress
/// is [Console::printing]; [cancel_print] stops it before its next line. Cancelled or failed, it
/// sends `on_cancel` (stop the motion, the heaters off, the settings back). It runs on whatever page
/// is shown
pub async fn stream(studio: Studio, name: String, tag: &str, lines: Vec<String>, on_cancel: Vec<String>) -> Result<(), String> {
    let console = studio.console;
    if !console.is_open() {
        return Err(t!("The board is not connected"));
    }
    if console.printing.with_untracked(Option::is_some) {
        return Err(t!("A print is running"));
    }
    let total = lines.len();
    console.push(LineKind::Note, t!("Printing {name}: {n} lines", name = name.clone(), n = total));
    console.cancel.set_value(Halt::No);
    console.quiet.set_value(true);
    console.printing.set(Some(PrintJob { name, tag: tag.to_string(), sent: 0, total }));
    let mut result = Ok(());
    for (i, line) in lines.iter().enumerate() {
        if console.cancel.get_value() != Halt::No {
            result = Err("cancelled".to_string());
            break;
        }
        // The heating and the homing take minutes: every line received restarts the wait
        let replies = match glue::serial_command(line, STREAM_TIMEOUT_MS).await {
            Ok(replies) => replies,
            // Not waited for any more: the quick stop of the cancel went past it
            Err(_) if console.cancel.get_value() != Halt::No => {
                result = Err("cancelled".to_string());
                break;
            }
            Err(error) => {
                result = Err(format!("{line}: {error}"));
                break;
            }
        };
        // A failed line stops the print; a refused value (`echo:?…`) does not, as other hosts: the
        // console shows it as an error
        if let Some(error) = replies.iter().find_map(|l| match classify(l) {
            Reply::Error(e) => Some(e),
            _ => None,
        }) {
            result = Err(t!("Line {n} ({line}): {error}", n = i + 1, line = line.clone(), error = error));
            break;
        }
        // The progress shown at most every few lines (no redraw per line)
        if i % 10 == 0 || i + 1 == total {
            console.printing.update(|p| {
                if let Some(p) = p {
                    p.sent = i + 1;
                }
            });
        }
    }
    console.quiet.set_value(false);
    console.printing.set(None);
    match &result {
        Ok(()) => console.push(LineKind::Note, t!("Print sent: the board finishes its last moves")),
        Err(error) => {
            if error != "cancelled" {
                console.push(LineKind::Error, error.as_str());
            }
            if console.cancel.get_value() != Halt::Stopped && console.is_open() {
                console.push(LineKind::Note, t!("Print stopped: motion, heaters and fan off"));
                // The late replies of what the quick stop cut must not answer the cancel commands
                // (nor another command meanwhile)
                console.stopping.set_value(true);
                if console.cancel.get_value() == Halt::Cancel {
                    let _ = glue::serial_sync(800, 5000).await;
                }
                for command in &on_cancel {
                    let _ = console.command(command, SHORT_TIMEOUT_MS).await;
                }
                console.stopping.set_value(false);
            }
        }
    }
    result
}

/// Stops the print being streamed: a quick stop (`M410`) past the queue of commands, so that it
/// does not wait for the line that runs (a heating, a homing, a probing that take minutes), and
/// no line more; then its cancel commands
pub fn cancel_print(studio: Studio) {
    let console = studio.console;
    if console.printing.with_untracked(Option::is_none) || console.cancel.get_value() != Halt::No {
        return;
    }
    console.cancel.set_value(Halt::Cancel);
    console.push(LineKind::Sent, studio_core::verify::QUICK_STOP);
    spawn_local(async move {
        if let Err(error) = glue::serial_urgent(studio_core::verify::QUICK_STOP).await {
            console.push(LineKind::Note, format!("{}: {error}", studio_core::verify::QUICK_STOP));
        }
    });
}

/// The Cancel of what runs (Verify and adjust): a quick stop (`M410`) past the queue of commands,
/// the machine kept on (printhor ends the probing, the homing or the moves; a heating goes on),
/// then the replies realigned and `undo` sent (the heater of an autotune off)
pub async fn quick_stop(studio: Studio, undo: &[String]) -> Result<(), String> {
    studio.console.push(LineKind::Sent, studio_core::verify::QUICK_STOP);
    urgent(studio, studio_core::verify::QUICK_STOP, t!("Quick stop sent"), undo).await
}

/// The emergency stop: `M112` past the queue of commands (whatever runs or waits, it gets there at
/// once), then the replies realigned. printhor stops the motion, turns the heaters, the fans and
/// the tool off and releases the motors
pub async fn emergency_stop(studio: Studio) -> Result<(), String> {
    let console = studio.console;
    console.push(LineKind::Sent, studio_core::verify::STOP);
    console.task.set(None);
    if console.printing.with_untracked(Option::is_some) {
        console.cancel.set_value(Halt::Stopped);
    }
    urgent(studio, studio_core::verify::STOP, t!("Emergency stop sent"), &[]).await
}

/// A stop past the queue of commands (`line`, then `sent` noted), and the replies realigned: the
/// late replies of the dropped commands come right after, they must not answer the next ones. Then
/// `undo`, and the replies realigned again: what it ends answers late (an autotune, its deferred
/// `ok` at the next control period of printhor, 500 ms)
async fn urgent(studio: Studio, line: &str, sent: String, undo: &[String]) -> Result<(), String> {
    let console = studio.console;
    console.stopping.set_value(true);
    let result: Result<(), String> = async {
        glue::serial_urgent(line).await?;
        console.push(LineKind::Note, sent);
        glue::serial_sync(800, 5000).await?;
        if !undo.is_empty() {
            for command in undo {
                console.command(command, SHORT_TIMEOUT_MS).await?;
            }
            glue::serial_sync(800, 5000).await?;
        }
        Ok(())
    }
    .await;
    console.stopping.set_value(false);
    result
}

impl Default for Console {
    fn default() -> Self {
        Self::new()
    }
}

/// The console ports of the configuration
fn ports(studio: Studio) -> Vec<ConsolePort> {
    studio.with_resolved(console_ports).unwrap_or_default()
}

/// Looks for the port of the last connection ([Console::remembered])
pub fn find_remembered(studio: Studio) {
    spawn_local(async move {
        let remembered = glue::serial_remembered().await;
        if studio.console.remembered.get_untracked() != remembered {
            studio.console.remembered.set(remembered);
        }
    });
}

/// Opens a port and identifies the firmware: the one of the last connection when it is there,
/// unless `choose` (or there is none): then the user picks it
pub fn connect(studio: Studio, choose: bool) {
    let console = studio.console;
    let ports = ports(studio);
    let usb = ports.iter().find_map(|p| match p {
        ConsolePort::Usb(u) => Some((u.vendor_id, u.product_id)),
        _ => None,
    });
    let filter = if console.any_port.get_untracked() { None } else { usb };
    let baud = match console.baud.get_untracked() {
        0 => ports.first().map(ConsolePort::baud).unwrap_or(115_200),
        b => b,
    };
    spawn_local(async move {
        let reused = match choose {
            true => None,
            false => glue::serial_reuse().await,
        };
        let description = match reused {
            Some(d) => d,
            None => match glue::serial_pick(filter).await {
                Ok(Some(d)) => d,
                Ok(None) => return,
                Err(error) => {
                    console.link.set(Link::Lost(t!("No port: {error}", error = error)));
                    return;
                }
            },
        };
        console.remembered.set(Some(description.clone()));
        console.link.set(Link::Opening);
        let opened = glue::serial_open(
            baud,
            move |line| {
                let kind = match classify(&line) {
                    Reply::Ok if console.quiet.get_value() => return,
                    Reply::Ok => LineKind::Ok,
                    Reply::Error(_) | Reply::Rejected(_) => LineKind::Error,
                    _ => LineKind::Received,
                };
                console.push(kind, line);
            },
            move |error| {
                console.task.set(None);
                match error {
                    Some(error) => {
                        console.push(LineKind::Note, t!("Connection lost: {error}", error = error));
                        console.link.set(Link::Lost(t!("The connection was lost ({error}).", error = error)));
                    }
                    None => {
                        console.push(LineKind::Note, t!("Disconnected"));
                        console.link.set(Link::Closed);
                    }
                }
            },
        )
        .await;
        if let Err(error) = opened {
            console.link.set(Link::Lost(t!("Could not open {port}: {error} (is another program using it?)", port = description, error = error)));
            return;
        }
        console.push(LineKind::Note, t!("Connected to {port} at {baud} baud", port = description, baud = baud));
        console.link.set(Link::Open(description));
        identify(studio).await;
    });
}

pub fn disconnect(studio: Studio) {
    spawn_local(async move {
        glue::serial_close().await;
        studio.console.firmware.set(None);
    });
}

/// `M115`: what runs on the board
async fn identify(studio: Studio) {
    let console = studio.console;
    console.task.set(Some(t!("Identifying the firmware (M115)")));
    let reply = console.command("M115", IDENTIFY_TIMEOUT_MS).await;
    console.task.set(None);
    match reply {
        Ok(lines) => match parse_m115(&lines) {
            Some(info) => console.firmware.set(Some(info)),
            None => console.push(LineKind::Note, t!("M115 gave no FIRMWARE_NAME: is this printhor?")),
        },
        Err(_) => console.push(
            LineKind::Note,
            t!("No answer to M115: check the baud rate, or wait for the board to start and send M115 below."),
        ),
    }
}

/// The settings script of the configuration
fn script(studio: Studio, scope: SettingsScope) -> Option<String> {
    studio.with_resolved(|r| settings_gcode(r, scope))
}

/// Applies the runtime settings (one command at a time), saves them when the build has an EEPROM
/// (unless something failed) and checks them against the `M503` that ends the script
pub fn apply_settings(studio: Studio) {
    let console = studio.console;
    let scope = if console.only_changed.get_untracked() { SettingsScope::Changed } else { SettingsScope::All };
    let (Some(script), Some(expected)) = (script(studio, scope), script(studio, SettingsScope::All)) else { return };
    let commands = script_commands(&script);
    console.failures.set(Vec::new());
    console.checks.set(None);
    spawn_local(async move {
        let total = commands.len();
        let mut failed = Vec::new();
        for (n, command) in commands.iter().enumerate() {
            if command.starts_with("M500") && !failed.is_empty() {
                console.push(LineKind::Note, t!("Not saved (M500 skipped): some settings failed"));
                continue;
            }
            console.task.set(Some(t!("Applying {n}/{total}: {command}", n = n + 1, total = total, command = command)));
            match console.command(command, SETTING_TIMEOUT_MS).await {
                Ok(lines) => {
                    if let Some(error) = failure(&lines) {
                        failed.push(format!("{command}: {error}"));
                    }
                    if command.starts_with("M503") {
                        console.checks.set(Some(verify(&expected, &parse_report(&lines))));
                    }
                }
                Err(error) => {
                    failed.push(format!("{command}: {error}"));
                    if !console.is_open() {
                        break;
                    }
                }
            }
        }
        console.failures.set(failed);
        console.task.set(None);
    });
}

/// `M503`, checked against every setting of the configuration
pub fn verify_settings(studio: Studio) {
    let console = studio.console;
    let Some(expected) = script(studio, SettingsScope::All) else { return };
    spawn_local(async move {
        console.task.set(Some(t!("Reading the settings (M503)")));
        if let Ok(lines) = console.command("M503", SETTING_TIMEOUT_MS).await {
            console.checks.set(Some(verify(&expected, &parse_report(&lines))));
        }
        console.task.set(None);
    });
}

fn send(studio: Studio, text: String) {
    let console = studio.console;
    let text = text.trim().to_string();
    if text.is_empty() {
        return;
    }
    console.history.update_value(|h| {
        h.retain(|t| *t != text);
        h.push(text.clone());
        if h.len() > 100 {
            h.remove(0);
        }
    });
    console.history_at.set_value(console.history.with_value(|h| h.len()));
    spawn_local(async move {
        for command in script_commands(&text) {
            if console.command(&command, CONSOLE_TIMEOUT_MS).await.is_err() {
                break;
            }
        }
    });
}

/// Reboots the running printhor (RP2040) in BOOTSEL mode through its USB reset interface, so a
/// UF2 can be written to its drive without pressing buttons
pub fn reboot_to_bootsel(studio: Studio, usb: UsbDevice) {
    spawn_local(async move {
        // The reboot ends the serial connection anyway
        if studio.console.is_open() {
            glue::serial_close().await;
        }
        match glue::usb_reboot_bootsel(usb.vendor_id, usb.product_id).await {
            Ok(true) => {
                studio.console.push(LineKind::Note, t!("Rebooting into BOOTSEL: the RPI-RP2 drive appears in a few seconds"));
                studio.notify(t!("The board restarts in BOOTSEL mode: its drive appears in a few seconds"));
            }
            Ok(false) => {}
            Err(error) => studio.notify(t!("Could not reboot it ({error}): use the BOOTSEL and RESET buttons", error = error)),
        }
    });
}

/// What the identification says about the configuration
fn fit_view(studio: Studio, info: &FirmwareInfo) -> impl IntoView + use<> {
    let catalog = studio.catalog.get();
    let board = studio.with_resolved(|r| r.board.clone());
    let (Some(catalog), Some(board)) = (catalog, board) else { return None };
    let (class, text) = match fit(info, &board, &catalog.source.version) {
        Fit::Matches => ("ok small", t!("printhor {version} on the {board}: it matches this configuration.", version = catalog.source.version, board = board.label)),
        Fit::OtherFirmware(what) => ("small note", t!("This board runs {what}, not printhor: flash it first.", what = what)),
        Fit::OtherBoard { expected, found } => (
            "small note",
            t!("This printhor reports the board {found}; the configuration is for {expected} ({board}). Settings meant for another board may not fit.", found = found, expected = expected, board = board.label),
        ),
        Fit::OtherVersion { expected, found } => (
            "small note",
            t!("This board runs printhor {found}; the configuration comes from {expected}. Flash the new build to get its features.", found = found, expected = expected),
        ),
    };
    Some(view! { <p class=format!("console-fit {class}")>{text}</p> })
}

fn line_class(kind: LineKind) -> &'static str {
    match kind {
        LineKind::Sent => "log-cmd",
        LineKind::Received => "",
        LineKind::Ok => "log-faint",
        LineKind::Error => "log-error",
        LineKind::Note => "log-warn",
    }
}

#[component]
fn ChecksTable(checks: Vec<Check>) -> impl IntoView {
    let same = checks.iter().filter(|c| c.status == CheckStatus::Same).count();
    let different = checks.iter().filter(|c| c.status == CheckStatus::Different).count();
    let missing = checks.iter().filter(|c| c.status == CheckStatus::NotReported).count();
    let summary = t!(
        "{same} as configured \u{b7} {different} different \u{b7} {missing} not reported by M503",
        same = same,
        different = different,
        missing = missing
    );
    let rows = checks
        .into_iter()
        .map(|c| {
            let (class, mark) = match c.status {
                CheckStatus::Same => ("ok", "\u{2713}"),
                CheckStatus::Different => ("field-error", "\u{2717}"),
                CheckStatus::NotReported => ("muted", "\u{2013}"),
            };
            view! {
                <tr class=format!("check-{}", match c.status { CheckStatus::Same => "same", CheckStatus::Different => "different", CheckStatus::NotReported => "missing" })>
                    <td><code>{format!("{} {}", c.code, c.word)}</code></td>
                    <td class="num">{gcode_number(c.expected)}</td>
                    <td class="num">{c.reported.map(gcode_number).unwrap_or_else(|| "\u{2013}".into())}</td>
                    <td class=class>{mark}</td>
                </tr>
            }
        })
        .collect_view();
    let summary_class = if different > 0 { "small field-error" } else { "small ok" };
    view! {
        <div class="console-checks" id="console-checks">
            <p class=summary_class>{summary}</p>
            <table class="breakdown">
                <thead>
                    <tr><th>{t!("Setting")}</th><th class="num">{t!("Configured")}</th><th class="num">{t!("On the board")}</th><th><span class="visually-hidden">{t!("Check")}</span></th></tr>
                </thead>
                <tbody>{rows}</tbody>
            </table>
        </div>
    }
}

/// The "Board console" panel of the Flash step
#[component]
pub fn ConsolePanel() -> impl IntoView {
    let studio = use_studio();
    let console = studio.console;
    let supported = glue::serial_supported();
    if supported {
        find_remembered(studio);
    }
    let ports_text = move || {
        let ports = ports(studio);
        if ports.is_empty() {
            t!("This build has no serial port enabled.")
        } else {
            t!("This build answers on: {ports}.", ports = ports.iter().map(ConsolePort::label).collect::<Vec<_>>().join(" \u{b7} "))
        }
    };
    let has_usb = move || ports(studio).iter().any(|p| matches!(p, ConsolePort::Usb(_)));
    // RP2040: the running printhor reboots into its UF2 boot loader over WebUSB
    let reset_usb = move || {
        ports(studio).into_iter().find_map(|p| match p {
            ConsolePort::Usb(usb) if usb.reset_interface && glue::usb_supported() => Some(usb),
            _ => None,
        })
    };
    let bootsel = move || {
        reset_usb().map(|usb| {
            view! {
                <div class="row-actions console-bootsel">
                    <button class="btn" id="usb-bootsel" on:click=move |_| reboot_to_bootsel(studio, usb)>
                        {t!("Reboot into BOOTSEL")}
                    </button>
                    <span class="muted small">{t!("To flash a new UF2 without pressing BOOT and RESET (WebUSB).")}</span>
                </div>
            }
        })
    };
    let default_baud = move || ports(studio).first().map(ConsolePort::baud).unwrap_or(115_200);
    let badge = move || match console.link.get() {
        Link::Open(_) => view! { <span class="badge badge-ok">{t!("connected")}</span> }.into_any(),
        Link::Opening => view! { <span class="badge">{t!("opening\u{2026}")}</span> }.into_any(),
        _ => view! { <span class="badge">{t!("not connected")}</span> }.into_any(),
    };
    let log_ref = NodeRef::<leptos::html::Div>::new();
    Effect::new(move |_| {
        if let Some(element) = log_ref.get() {
            glue::follow_tail(&element);
        }
    });
    let input = RwSignal::new(String::new());
    let on_key = move |ev: leptos::ev::KeyboardEvent| {
        let step = match ev.key().as_str() {
            "ArrowUp" => -1isize,
            "ArrowDown" => 1,
            _ => return,
        };
        ev.prevent_default();
        let len = console.history.with_value(|h| h.len());
        let at = (console.history_at.get_value() as isize + step).clamp(0, len as isize) as usize;
        console.history_at.set_value(at);
        input.set(console.history.with_value(|h| h.get(at).cloned().unwrap_or_default()));
    };

    let closed = move || {
        let message = console.link.with(|l| match l {
            Link::Lost(m) => Some(m.clone()),
            _ => None,
        });
        view! {
            <p class="muted small">
                {t!("Talk to the printhor running on the board: check what it runs, apply the runtime settings of this \
                 configuration and save them, or send G-code.")}
            </p>
            <p class="small">{ports_text}</p>
            <div class="row-actions console-connect">
                <button class="btn btn-primary" id="console-connect" on:click=move |_| connect(studio, false)>
                    {move || match console.remembered.get() {
                        Some(_) => t!("Connect"),
                        None => t!("Connect\u{2026}"),
                    }}
                </button>
                {move || console.remembered.get().map(|port| view! {
                    <button
                        class="btn"
                        id="console-pick"
                        title=t!("The last port ({port}) is taken without asking: pick another one", port = port)
                        on:click=move |_| connect(studio, true)
                    >
                        {t!("Choose another port\u{2026}")}
                    </button>
                })}
                <label class="small">
                    {t!("Baud ")}
                    <select
                        id="console-baud"
                        on:change=move |ev| console.baud.set(event_target_value(&ev).parse().unwrap_or(0))
                    >
                        {move || {
                            let current = match console.baud.get() { 0 => default_baud(), b => b };
                            let mut rates = vec![9_600u32, 57_600, 115_200, 230_400, 250_000, 460_800, 921_600];
                            if !rates.contains(&current) {
                                rates.push(current);
                                rates.sort();
                            }
                            rates
                                .into_iter()
                                .map(|rate| view! { <option value=rate.to_string() selected=rate == current>{rate.to_string()}</option> })
                                .collect_view()
                        }}
                    </select>
                </label>
                <Show when=has_usb>
                    <label class="switch-label small">
                        <input
                            type="checkbox"
                            class="switch"
                            id="console-any-port"
                            prop:checked=move || console.any_port.get()
                            on:change=move |ev| console.any_port.set(event_target_checked(&ev))
                        />
                        {t!("Any serial port (adapters, ST-Link)")}
                    </label>
                </Show>
            </div>
            <p class="muted small">
                {move || if has_usb() {
                    t!("The picker lists printhor's USB port (the baud rate does not matter there). A UART needs its baud rate.")
                } else {
                    t!("Pick the port of the board (for a Nucleo, the ST-Link virtual COM port) at the baud rate of the build.")
                }}
            </p>
            {message.map(|m| view! { <p class="small field-error console-message">{m}</p> })}
        }
        .into_any()
    };

    let open = move || {
        let description = console.link.with(|l| match l {
            Link::Open(d) => d.clone(),
            _ => String::new(),
        });
        let firmware = move || {
            console.firmware.get().map(|info| {
                let version = info.version.clone().unwrap_or_default();
                let board = info.board.clone().unwrap_or_else(|| "\u{2013}".into());
                let machine = info.machine_type.clone().unwrap_or_else(|| "\u{2013}".into());
                let fit = fit_view(studio, &info);
                view! {
                    <dl class="facts" id="console-firmware">
                        <dt>{t!("Firmware")}</dt><dd>{format!("{} {version}", info.name)}</dd>
                        <dt>{t!("Board")}</dt><dd>{board}</dd>
                        <dt>{t!("Machine")}</dt><dd>{machine}</dd>
                    </dl>
                    {fit}
                }
            })
        };
        let eeprom = move || studio.with_resolved(|r| r.has_feature("with-eeprom")).unwrap_or(false);
        view! {
            <dl class="facts">
                <dt>{t!("Port")}</dt><dd>{description}</dd>
            </dl>
            {firmware}
            <div class="row-actions console-actions">
                <button
                    class="btn btn-primary"
                    id="console-apply"
                    disabled=move || console.is_busy()
                    title=move || console.busy_reason()
                    on:click=move |_| apply_settings(studio)
                >
                    {move || if eeprom() { t!("Apply and save settings") } else { t!("Apply settings") }}
                </button>
                <button class="btn" id="console-verify" disabled=move || console.is_busy() title=move || console.busy_reason() on:click=move |_| verify_settings(studio)>
                    {t!("Check (M503)")}
                </button>
                <button class="btn" id="console-disconnect" on:click=move |_| disconnect(studio)>
                    {t!("Disconnect")}
                </button>
            </div>
            <label class="switch-label small">
                <input
                    type="checkbox"
                    class="switch"
                    name="console-only-changed"
                    prop:checked=move || console.only_changed.get()
                    on:change=move |ev| console.only_changed.set(event_target_checked(&ev))
                />
                {t!("Only the settings this configuration changes")}
            </label>
            <p class="muted small">
                {move || if eeprom() {
                    t!("The settings script of Review & build, one command at a time, then M500 (saved) and M503 (checked below).")
                } else {
                    t!("This build has no EEPROM: the settings last until the next reset.")
                }}
            </p>
            {move || console.task.get().map(|t| view! { <p class="small console-task" id="console-task">{t}</p> })}
            {move || console.printing.get().map(|p| view! {
                <p class="small console-task">{t!("Printing {name}: {sent}/{total} lines", name = p.name, sent = p.sent, total = p.total)}</p>
            })}
            {move || {
                let failures = console.failures.get();
                (!failures.is_empty()).then(|| view! {
                    <ul class="small field-error console-failures">
                        {failures.into_iter().map(|f| view! { <li>{f}</li> }).collect_view()}
                    </ul>
                })
            }}
            {move || console.checks.get().map(|checks| view! { <ChecksTable checks=checks /> })}
        }
        .into_any()
    };

    view! {
        <section class="panel" id="section-console" data-spy>
            <header class="panel-head">
                <h2>{t!("Board console")}</h2>
                {badge}
            </header>
            <div class="panel-body">
                {if supported {
                    view! {
                        {move || if console.is_open() { open() } else { closed() }}
                        <div class="console-log build-log" id="console-log" node_ref=log_ref role="log">
                            <For
                                each=move || console.log.with(|l| l.iter().map(|line| line.id).collect::<Vec<_>>())
                                key=|id| *id
                                children=move |id| {
                                    let (kind, text) = console.log.with_untracked(|l| {
                                        l.binary_search_by_key(&id, |line| line.id)
                                            .ok()
                                            .map(|n| (l[n].kind, l[n].text.clone()))
                                            .unwrap_or((LineKind::Note, String::new()))
                                    });
                                    let text = if kind == LineKind::Sent { format!("> {text}") } else { text };
                                    view! { <div class=line_class(kind)>{text}</div> }
                                }
                            />
                        </div>
                        <form
                            class="inline-form console-input"
                            on:submit=move |ev| {
                                ev.prevent_default();
                                send(studio, input.get_untracked());
                                input.set(String::new());
                            }
                        >
                            <input
                                type="text"
                                id="console-command"
                                placeholder=t!("G-code, e.g. M114 (\u{2191}\u{2193} history)")
                                aria-label=t!("G-code command")
                                spellcheck="false"
                                autocomplete="off"
                                disabled=move || !console.is_open()
                                title=move || console.closed_reason()
                                prop:value=move || input.get()
                                on:input=move |ev| input.set(event_target_value(&ev))
                                on:keydown=on_key
                            />
                            <button class="btn" type="submit" id="console-send" disabled=move || !console.is_open() title=move || console.closed_reason()>
                                {t!("Send")}
                            </button>
                        </form>
                        {bootsel}
                    }
                    .into_any()
                } else {
                    view! {
                        <p class="small note">
                            {t!("This browser has no Web Serial (Chrome, Edge and Opera on a computer have it). Use a terminal \
                             program (Pronterface, screen, PuTTY\u{2026}) with the settings script of Review & build.")}
                        </p>
                        <p class="small">{ports_text}</p>
                    }
                    .into_any()
                }}
            </div>
        </section>
    }
}
