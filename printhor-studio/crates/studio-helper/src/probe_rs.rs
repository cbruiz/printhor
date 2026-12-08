//! probe-rs, run by the helper to flash a board through a debug probe (ST-Link, CMSIS-DAP, J-Link)
//! wired to its SWD header: `probe-rs download --verify --chip <chip>` writes the ELF where it is
//! linked (after the bootloader of the board, if any: the erase only takes the sectors written),
//! then `probe-rs reset` starts it.
//!
//! The one in `PATH`, else the one `cargo install probe-rs-tools` puts in `~/.cargo/bin` (or
//! `$CARGO_HOME/bin`). The helper does not download it: it would need a checksum pinned per
//! release and platform, as picotool has.
//!
//! Its progress: probe-rs only draws its progress bars (`Erasing`, `Programming`, `Verifying`...)
//! on a terminal, and has no machine-readable output. On Unix it runs on a terminal of its own (a
//! pseudo-terminal) and the helper reads the step and its percentage from the bars
//! ([parse_progress]). probe-rs adds every bar as soon as it knows the flash layout, and redraws
//! them all together: the steps not started yet are drawn too, idle (`Verifying ⠁   0% [----]`).
//! Only a bar that runs or is done tells the step. Elsewhere only the steps the helper takes are
//! known.

use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::Duration;

use studio_core::helper::ProbeStep;
use studio_core::t;

use crate::sandbox::{Log, run_logged_for};

/// Erasing, writing and verifying a few hundred KB takes some seconds; a slow probe, a minute
const DOWNLOAD_TIMEOUT: Duration = Duration::from_secs(240);
const RESET_TIMEOUT: Duration = Duration::from_secs(30);

/// How to install probe-rs, when it is not found
pub fn install_hint() -> String {
    t!("probe-rs is not installed: install it with `cargo install probe-rs-tools --locked` (or the installer of \
     probe.rs), then try again. The helper finds it in PATH or in ~/.cargo/bin.")
}

#[derive(Clone, Debug)]
pub struct ProbeRs {
    program: PathBuf,
}

impl ProbeRs {
    /// The probe-rs of `PATH`, else the one of the cargo home of the user
    pub fn find() -> Option<Self> {
        let name = format!("probe-rs{}", std::env::consts::EXE_SUFFIX);
        let candidates = std::iter::once(PathBuf::from(&name)).chain(cargo_bin().map(|dir| dir.join(&name)));
        candidates.map(|program| ProbeRs { program }).find(|p| p.version().is_some())
    }

    pub fn program(&self) -> &Path {
        &self.program
    }

    fn command(&self, args: &[&str]) -> Command {
        let mut command = Command::new(&self.program);
        command.args(args).stdin(Stdio::null());
        command
    }

    /// `probe-rs --version` (`probe-rs 0.31.0 (git commit: 3de1cae)`), when it runs
    pub fn version(&self) -> Option<String> {
        let output = self.command(&["--version"]).stderr(Stdio::null()).output().ok()?;
        if !output.status.success() {
            return None;
        }
        String::from_utf8_lossy(&output.stdout).lines().map(str::trim).find(|l| !l.is_empty()).map(str::to_string)
    }

    /// Writes, verifies and starts a firmware: its ELF, or a raw binary at `bin_base` (a published
    /// build). `step` follows it: the step and the share of it done, when known
    pub fn download(&self, chip: &str, image: &Path, bin_base: Option<u32>, log: &Log, step: &dyn Fn(ProbeStep, Option<u8>)) -> Result<(), String> {
        // What probe-rs said, to explain a failure (the error is its exit status)
        let said = std::sync::Arc::new(std::sync::Mutex::new(String::new()));
        let log: Log = {
            let (log, said) = (log.clone(), said.clone());
            std::sync::Arc::new(move |line: &str| {
                let mut said = said.lock().unwrap_or_else(|e| e.into_inner());
                said.push_str(line);
                said.push(' ');
                log(line);
            })
        };
        let fail = |e: String| explain(&format!("{e}: {}", said.lock().unwrap_or_else(|e| e.into_inner())));
        let path = image.to_string_lossy();
        let base = bin_base.map(|base| format!("{base:#010x}"));
        let mut args = vec!["download", "--verify", "--chip", chip];
        if let Some(base) = &base {
            args.extend(["--binary-format", "bin", "--base-address", base]);
        }
        args.push(&path);
        step(ProbeStep::Connecting, None);
        log(&format!("$ probe-rs {}", args.join(" ")));
        run_with_progress(self.command(&args), &log, step, DOWNLOAD_TIMEOUT).map_err(fail)?;
        step(ProbeStep::Restarting, None);
        log(&format!("$ probe-rs reset --chip {chip}"));
        run_logged_for(self.command(&["reset", "--chip", chip]), &log, Some(RESET_TIMEOUT)).map_err(fail)
    }
}

/// Where a progress bar of probe-rs is, by the style it is drawn with (probe-rs 0.31,
/// `util/flash.rs`)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BarState {
    /// Not started: the step comes later (`Verifying ⠁   0% [----]`, or the label and the spinner
    /// alone when its length is not known)
    Idle,
    /// Running: the bytes, the rate and the time left (`(ETA 1s)`), or the time spent when its
    /// length is not known (`Erasing ⠁ 3s`)
    Running,
    /// Done: the time it took (`(took 1s)`), or the check mark of the spinner (`Erasing ✔ 3s`)
    Done,
}

/// A progress bar of probe-rs as it draws them on a terminal: the step right aligned, a spinner,
/// the percentage... (`      Erasing ⠁  45% [#########-----------]  12.00 KiB @ 30.00 KiB/s (ETA
/// 1s)`; a second bar of a step is numbered: `Programming 2`)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ProgressBar {
    pub step: ProbeStep,
    /// The share of the step done, when the bar has a length
    pub percent: Option<u8>,
    pub state: BarState,
}

/// The progress bar a line draws (see [ProgressBar]). `None` for any other line
pub fn parse_progress(line: &str) -> Option<ProgressBar> {
    const STEPS: [(&str, ProbeStep); 4] = [
        ("Erasing", ProbeStep::Erasing),
        ("Reading flash", ProbeStep::Reading),
        ("Programming", ProbeStep::Programming),
        ("Verifying", ProbeStep::Verifying),
    ];
    let line = line.trim_start();
    let (step, rest) = STEPS.into_iter().find_map(|(label, step)| line.strip_prefix(label).map(|rest| (step, rest)))?;
    // The label alone, or followed by a space (its number, the spinner): not a word that begins so
    if !(rest.is_empty() || rest.starts_with(' ')) {
        return None;
    }
    let percent = rest.split_whitespace().find_map(|w| w.strip_suffix('%')).and_then(|n| n.parse::<u8>().ok()).filter(|p| *p <= 100);
    // The number of a second bar of the step, then the spinner, then what the style draws
    let mut words = rest.split_whitespace().skip_while(|w| w.chars().all(|c| c.is_ascii_digit())).peekable();
    let spinner = words.next();
    let state = if spinner == Some("\u{2714}") || rest.contains("(took ") {
        BarState::Done
    } else if rest.contains("(ETA ") || (percent.is_none() && words.peek().is_some()) {
        BarState::Running
    } else {
        BarState::Idle
    };
    Some(ProgressBar { step, percent, state })
}

/// The text of terminal output without its escape sequences (colors, cursor moves, line clears)
/// nor control characters
fn strip_escapes(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    let mut chars = text.chars();
    while let Some(c) = chars.next() {
        if c == '\u{1b}' {
            // CSI (`ESC [`, parameters, up to its final byte, `@` to `~`), or a two characters one
            if chars.next() == Some('[') {
                for c in chars.by_ref() {
                    if ('@'..='~').contains(&c) {
                        break;
                    }
                }
            }
        } else if !c.is_control() {
            out.push(c);
        }
    }
    out
}

/// Runs probe-rs following its progress (see [parse_progress]): on a terminal of its own on Unix,
/// where it draws its progress bars. Every bar is redrawn several times a second, the idle and the
/// finished ones too: the step is the one of the last bar that runs or is done, and only goes
/// forward. `step` hears of each change. Only the last state of each bar goes to the log (done,
/// once), with every other line
fn run_with_progress(command: Command, log: &Log, step: &dyn Fn(ProbeStep, Option<u8>), timeout: Duration) -> Result<(), String> {
    let mut last = String::new();
    let mut finished = std::collections::HashSet::new();
    let mut current: Option<(ProbeStep, Option<u8>)> = None;
    let mut on_line = |line: &str| {
        let line = strip_escapes(line);
        let line = line.trim();
        if line.is_empty() {
            return;
        }
        match parse_progress(line) {
            Some(bar) => {
                let percent = match bar.state {
                    // A step to come: it tells nothing of where the flashing is
                    BarState::Idle => return,
                    BarState::Running => bar.percent,
                    BarState::Done => Some(100),
                };
                if current.is_none_or(|(s, p)| bar.step > s || (bar.step == s && percent != p)) {
                    current = Some((bar.step, percent));
                    step(bar.step, percent);
                }
                if bar.state == BarState::Done && finished.insert(line.to_string()) {
                    log(line);
                }
            }
            None if line != last => {
                log(line);
                last = line.to_string();
            }
            None => {}
        }
    };
    #[cfg(unix)]
    {
        run_on_terminal(command, &mut on_line, timeout)
    }
    #[cfg(not(unix))]
    {
        let lines = std::sync::Arc::new(std::sync::Mutex::new(Vec::<String>::new()));
        let collect: Log = {
            let lines = lines.clone();
            std::sync::Arc::new(move |line: &str| lines.lock().unwrap_or_else(|e| e.into_inner()).push(line.to_string()))
        };
        let result = run_logged_for(command, &collect, Some(timeout));
        for line in std::mem::take(&mut *lines.lock().unwrap_or_else(|e| e.into_inner())) {
            on_line(&line);
        }
        result
    }
}

/// Runs `command` with a pseudo-terminal as its standard output and error (stdin: none), passing
/// each line it draws (split at `\r` and `\n`, as raw text) to `on_line` as it comes, and stops
/// it after `timeout`
#[cfg(unix)]
fn run_on_terminal(mut command: Command, on_line: &mut dyn FnMut(&str), timeout: Duration) -> Result<(), String> {
    use std::io::Read;
    use std::os::fd::FromRawFd;
    let program = Path::new(command.get_program()).file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
    let (mut controller, mut terminal): (libc::c_int, libc::c_int) = (-1, -1);
    // Wide enough for a whole progress bar (probe-rs fits them to the width)
    let mut size = libc::winsize { ws_row: 24, ws_col: 160, ws_xpixel: 0, ws_ypixel: 0 };
    // SAFETY: openpty only writes the two descriptors (owned by the files below) and reads the size
    let opened = unsafe { libc::openpty(&mut controller, &mut terminal, std::ptr::null_mut(), std::ptr::null_mut(), &mut size) };
    if opened != 0 {
        return Err(format!("cannot open a terminal for {program}: {}", std::io::Error::last_os_error()));
    }
    // SAFETY: both descriptors were just opened, and nothing else owns them
    let (mut controller, terminal) = unsafe { (std::fs::File::from_raw_fd(controller), std::fs::File::from_raw_fd(terminal)) };
    let error = terminal.try_clone().map_err(|e| format!("cannot open a terminal for {program}: {e}"))?;
    command.stdin(Stdio::null()).stdout(Stdio::from(terminal)).stderr(Stdio::from(error));
    let mut child = command.spawn().map_err(|e| format!("cannot run {program}: {e}"))?;
    // Our copies of its terminal closed: the reading ends when the program does
    drop(command);
    let (lines, received) = std::sync::mpsc::channel::<String>();
    let reader = std::thread::spawn(move || {
        let mut pending = Vec::new();
        let mut buffer = [0u8; 4096];
        // Ok(0) or an error (EIO on Linux) once the program closed its terminal
        while let Ok(n) = controller.read(&mut buffer) {
            if n == 0 {
                break;
            }
            for &b in &buffer[..n] {
                if b == b'\n' || b == b'\r' {
                    if !pending.is_empty() {
                        let _ = lines.send(String::from_utf8_lossy(&pending).into_owned());
                        pending.clear();
                    }
                } else {
                    pending.push(b);
                }
            }
        }
        if !pending.is_empty() {
            let _ = lines.send(String::from_utf8_lossy(&pending).into_owned());
        }
    });
    let deadline = std::time::Instant::now() + timeout;
    let status = loop {
        while let Ok(line) = received.try_recv() {
            on_line(&line);
        }
        match child.try_wait() {
            Ok(Some(status)) => break Ok(status),
            Ok(None) if std::time::Instant::now() >= deadline => {
                let _ = child.kill();
                let _ = child.wait();
                break Err(format!("{program} did not return in {} s: stopped", timeout.as_secs()));
            }
            Ok(None) => std::thread::sleep(Duration::from_millis(50)),
            Err(e) => break Err(format!("{program} did not finish: {e}")),
        }
    };
    let _ = reader.join();
    while let Ok(line) = received.try_recv() {
        on_line(&line);
    }
    let status = status?;
    if status.success() { Ok(()) } else { Err(format!("{program} exited with {status}")) }
}

/// The bin directory of the cargo home (`$CARGO_HOME/bin`, else `~/.cargo/bin`)
fn cargo_bin() -> Option<PathBuf> {
    let home = std::env::var_os("CARGO_HOME").map(PathBuf::from).or_else(|| {
        std::env::var_os(if cfg!(windows) { "USERPROFILE" } else { "HOME" }).map(|h| PathBuf::from(h).join(".cargo"))
    })?;
    Some(home.join("bin"))
}

/// A failure of probe-rs, with what to check when it is the usual one
fn explain(error: &str) -> String {
    let lower = error.to_lowercase();
    if lower.contains("no probe") || lower.contains("probe was found") || lower.contains("no connected probes") {
        t!("No debug probe found: plug the probe (ST-Link, CMSIS-DAP, J-Link) into the computer and its SWD wires into the board, \
         and power the board.")
    } else {
        error.to_string()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_the_progress_bars() {
        let bar = |step, percent, state| Some(ProgressBar { step, percent, state });
        use BarState::*;
        let running = "      Erasing \u{2819}  45% [#########-----------]  12.00 KiB @  30.00 KiB/s (ETA 1s)";
        assert_eq!(parse_progress(running), bar(ProbeStep::Erasing, Some(45), Running));
        assert_eq!(parse_progress("  Programming 2 \u{2801}   7% [#-------] 1 KiB @ 2 KiB/s (ETA 3s)"), bar(ProbeStep::Programming, Some(7), Running));
        assert_eq!(parse_progress("Reading flash \u{2714} 100% [####################] 4 KiB @ 9 KiB/s (took 0s)"), bar(ProbeStep::Reading, Some(100), Done));
        // Drawn before it starts: idle, with its length or without it
        assert_eq!(parse_progress("    Verifying \u{2801}   0% [--------------------]"), bar(ProbeStep::Verifying, Some(0), Idle));
        assert_eq!(parse_progress("  Programming 2 \u{2809}   0% [--------------------]"), bar(ProbeStep::Programming, Some(0), Idle));
        assert_eq!(parse_progress("    Verifying \u{2801}"), bar(ProbeStep::Verifying, None, Idle));
        // Without a length: the time spent while it runs, the check mark once done
        assert_eq!(parse_progress("      Erasing \u{2819} 3s"), bar(ProbeStep::Erasing, None, Running));
        assert_eq!(parse_progress("      Erasing 2 \u{2819} 3s"), bar(ProbeStep::Erasing, None, Running));
        assert_eq!(parse_progress("      Erasing \u{2714} 4s"), bar(ProbeStep::Erasing, None, Done));
        assert_eq!(parse_progress("     Finished in 2.31s"), None);
        assert_eq!(parse_progress("Erasingly"), None);
        // As the terminal receives them: colors and line clears around
        let drawn = "\u{1b}[2K\u{1b}[1A\u{1b}[32;1m  Programming\u{1b}[0m \u{2802}  60% [##] 6 KiB @ 2 KiB/s (ETA 2s)";
        assert_eq!(parse_progress(&strip_escapes(drawn)), bar(ProbeStep::Programming, Some(60), Running));
    }

    /// The program runs on a terminal (probe-rs draws its bars there): its bars are followed as
    /// they come, the log keeps the last state of each one and the other lines. As probe-rs draws
    /// them: every bar from the start, idle until its step starts, all redrawn on every frame
    #[cfg(unix)]
    #[test]
    fn follows_a_program_on_a_terminal() {
        let script = r#"[ -t 2 ] && echo "on a terminal" >&2
frame() { printf '\033[2K%b\n\033[2K%b\n\033[2K%b\r\033[2A' "$1" "$2" "$3" >&2; }
e0='      Erasing \342\240\201   0% [----]'
p0='  Programming \342\240\201   0% [----]'
v0='    Verifying \342\240\201   0% [----]'
e9='      Erasing \342\234\224 100% [####] 4 KiB @ 2 KiB/s (took 1s)'
p9='  Programming \342\234\224 100% [####] 4 KiB @ 2 KiB/s (took 2s)'
v9='    Verifying \342\234\224 100% [####] 4 KiB @ 4 KiB/s (took 1s)'
frame "$e0" "$p0" "$v0"
frame '      Erasing \342\240\211  10% [#---] 1 KiB @ 2 KiB/s (ETA 1s)' "$p0" "$v0"
frame "$e9" "$p0" "$v0"
frame "$e9" '  Programming \342\240\201  50% [##--] 2 KiB @ 2 KiB/s (ETA 1s)' "$v0"
frame "$e9" '  Programming \342\240\201  80% [###-] 3 KiB @ 2 KiB/s (ETA 1s)' "$v0"
frame "$e9" "$p9" '    Verifying \342\240\201  30% [#---] 1 KiB @ 4 KiB/s (ETA 1s)'
frame "$e9" "$p9" "$v9"
printf '\033[3B     \033[32;1mFinished\033[0m in 4.00s\n' >&2"#;
        let mut command = Command::new("sh");
        command.args(["-c", script]);
        let lines = std::sync::Arc::new(std::sync::Mutex::new(Vec::<String>::new()));
        let log: Log = {
            let lines = lines.clone();
            std::sync::Arc::new(move |line: &str| lines.lock().unwrap().push(line.to_string()))
        };
        let steps = std::sync::Mutex::new(Vec::new());
        run_with_progress(command, &log, &|s, p| steps.lock().unwrap().push((s, p)), Duration::from_secs(10)).unwrap();
        let lines = lines.lock().unwrap().clone();
        assert_eq!(
            lines,
            [
                "on a terminal",
                "Erasing \u{2714} 100% [####] 4 KiB @ 2 KiB/s (took 1s)",
                "Programming \u{2714} 100% [####] 4 KiB @ 2 KiB/s (took 2s)",
                "Verifying \u{2714} 100% [####] 4 KiB @ 4 KiB/s (took 1s)",
                "Finished in 4.00s"
            ],
            "{lines:?}"
        );
        assert_eq!(
            *steps.lock().unwrap(),
            [
                (ProbeStep::Erasing, Some(10)),
                (ProbeStep::Erasing, Some(100)),
                (ProbeStep::Programming, Some(50)),
                (ProbeStep::Programming, Some(80)),
                (ProbeStep::Programming, Some(100)),
                (ProbeStep::Verifying, Some(30)),
                (ProbeStep::Verifying, Some(100))
            ]
        );
    }

    #[test]
    fn explains_a_missing_probe() {
        assert!(explain("Error: No connected probes were found.").contains("SWD"));
        assert_eq!(explain("exit status 1"), "exit status 1");
    }
}
