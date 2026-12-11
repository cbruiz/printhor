//! The serial console of a running printhor: what its replies mean, who is on the other end
//! (`M115`), and whether its settings are the configured ones (`M503`).
//!
//! printhor answers every command with zero or more lines and then `ok`, the Marlin way:
//! information as `echo:` lines, failures as `error; …` lines (still followed by `ok`),
//! `Resend: N` after a checksum mismatch. `M503` prints the settings as G-code (`echo:  M92 X80.0`).

use std::collections::BTreeMap;

use crate::catalog::{Board, UsbDevice};
use crate::spec::ResolvedSpec;

/// What a line received from the board says
#[derive(Clone, Debug, PartialEq)]
pub enum Reply {
    /// The command is done
    Ok,
    /// Information (`echo:`), without the prefix
    Echo(String),
    /// The command failed (`error; …`, `Error:…`, `!!`)
    Error(String),
    /// The command ran but refused a value (`echo:?…`, as Marlin: `?L value out of range (0-20).`),
    /// without the prefix. Its `ok` follows: only this line tells
    Rejected(String),
    /// Send line N again (checksummed protocol)
    Resend(u32),
    /// Still working on it (`echo:busy: processing`)
    Busy,
    /// Anything else (`M114` positions, `M119` states, temperatures...)
    Other(String),
}

pub fn classify(line: &str) -> Reply {
    let line = line.trim();
    if line == "ok" || line.starts_with("ok ") {
        return Reply::Ok;
    }
    let lower = line.to_ascii_lowercase();
    if let Some(rest) = lower.strip_prefix("resend:") {
        return rest.trim().parse().map(Reply::Resend).unwrap_or_else(|_| Reply::Other(line.to_string()));
    }
    if lower.starts_with("error") || line.starts_with("!!") {
        let message = line.trim_start_matches("!!");
        let message = message
            .split_once([';', ':'])
            .filter(|(head, _)| head.trim().eq_ignore_ascii_case("error"))
            .map(|(_, rest)| rest)
            .unwrap_or(message);
        return Reply::Error(message.trim().to_string());
    }
    if let Some(rest) = line.strip_prefix("echo:") {
        if rest.trim_start().starts_with("busy:") {
            return Reply::Busy;
        }
        if let Some(refused) = rest.trim_start().strip_prefix('?') {
            return Reply::Rejected(refused.trim().to_string());
        }
        return Reply::Echo(rest.to_string());
    }
    Reply::Other(line.to_string())
}

/// What the reply of a command says went wrong, if anything: it failed (`error`) or refused a value
/// (`echo:?`, its `ok` notwithstanding). Every such line, joined (a refusal and then its error)
pub fn failure<S: AsRef<str>>(lines: &[S]) -> Option<String> {
    let found: Vec<String> = lines
        .iter()
        .filter_map(|l| match classify(l.as_ref()) {
            Reply::Error(e) | Reply::Rejected(e) => Some(e),
            _ => None,
        })
        .collect();
    (!found.is_empty()).then(|| found.join("; "))
}

/// The firmware on the other end, from its `M115` line
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FirmwareInfo {
    /// `FIRMWARE_NAME` (`PrinThor`, `Marlin`...)
    pub name: String,
    pub version: Option<String>,
    pub machine_type: Option<String>,
    pub board: Option<String>,
    pub processor: Option<String>,
    pub uuid: Option<String>,
    /// Every `KEY: value` field, as reported
    pub fields: BTreeMap<String, String>,
}

impl FirmwareInfo {
    pub fn is_printhor(&self) -> bool {
        self.name.eq_ignore_ascii_case("printhor")
    }
}

/// Parses the identification line of `M115` (`FIRMWARE_NAME: PrinThor FIRMWARE_VERSION: 0.0.5 …`,
/// or Marlin's `FIRMWARE_NAME:Marlin 2.1 (…) SOURCE_CODE_URL:…`), among the lines of the reply
pub fn parse_m115<S: AsRef<str>>(lines: &[S]) -> Option<FirmwareInfo> {
    let line = lines.iter().map(|l| l.as_ref()).find(|l| l.contains("FIRMWARE_NAME"))?;
    let text = line.trim().trim_start_matches("echo:").trim();
    // Keys: upper-case words ending in `:`, at the start or after a space
    let mut keys: Vec<(usize, usize, String)> = Vec::new();
    let bytes = text.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        if (i == 0 || bytes[i - 1] == b' ') && bytes[i].is_ascii_uppercase() {
            let mut j = i;
            while j < bytes.len() && (bytes[j].is_ascii_uppercase() || bytes[j].is_ascii_digit() || bytes[j] == b'_') {
                j += 1;
            }
            if j < bytes.len() && bytes[j] == b':' && j - i >= 3 {
                keys.push((i, j + 1, text[i..j].to_string()));
                i = j + 1;
                continue;
            }
        }
        i += 1;
    }
    let mut fields = BTreeMap::new();
    for (n, (_, value_start, key)) in keys.iter().enumerate() {
        let value_end = keys.get(n + 1).map(|k| k.0).unwrap_or(text.len());
        fields.insert(key.clone(), text[*value_start..value_end].trim().to_string());
    }
    let get = |key: &str| fields.get(key).filter(|v| !v.is_empty()).cloned();
    let mut name = get("FIRMWARE_NAME")?;
    let mut version = get("FIRMWARE_VERSION");
    // Marlin: the version follows the name
    if version.is_none()
        && let Some((first, rest)) = name.clone().split_once(' ')
    {
        name = first.to_string();
        version = Some(rest.trim().to_string());
    }
    Some(FirmwareInfo {
        name,
        version,
        machine_type: get("MACHINE_TYPE"),
        board: get("MACHINE_BOARD"),
        processor: get("MACHINE_PROCESSOR"),
        uuid: get("MACHINE_UUID").or_else(|| get("UUID")),
        fields,
    })
}

/// How the firmware on the other end fits the configuration
#[derive(Clone, Debug, PartialEq)]
pub enum Fit {
    /// printhor on the configured board, the catalog's version
    Matches,
    /// Not printhor
    OtherFirmware(String),
    /// printhor, on another board than configured (`MACHINE_BOARD`)
    OtherBoard { expected: String, found: String },
    /// printhor on the board, another version than the catalog's
    OtherVersion { expected: String, found: String },
}

pub fn fit(info: &FirmwareInfo, board: &Board, version: &str) -> Fit {
    if !info.is_printhor() {
        return Fit::OtherFirmware(format!("{} {}", info.name, info.version.clone().unwrap_or_default()).trim().to_string());
    }
    if let (Some(expected), Some(found)) = (&board.machine_board, &info.board)
        && expected != found
    {
        return Fit::OtherBoard { expected: expected.clone(), found: found.clone() };
    }
    match &info.version {
        Some(found) if found != version => Fit::OtherVersion { expected: version.to_string(), found: found.clone() },
        _ => Fit::Matches,
    }
}

/// A port where the console of a build answers
#[derive(Clone, Debug, PartialEq)]
pub enum ConsolePort {
    /// printhor's own USB serial (the baud rate does not matter)
    Usb(UsbDevice),
    /// A UART (`with-serial-port-N`) at its configured baud rate: a USB-serial adapter, the
    /// ST-Link virtual COM port of a Nucleo, a Raspberry Pi...
    Uart { port: u8, baud: u32 },
}

impl ConsolePort {
    pub fn label(&self) -> String {
        match self {
            ConsolePort::Usb(_) => "USB".into(),
            ConsolePort::Uart { port, baud } => crate::t!("Serial port {port} ({baud} baud)", port = port, baud = baud),
        }
    }

    /// The baud rate to open the port at
    pub fn baud(&self) -> u32 {
        match self {
            ConsolePort::Usb(_) => 115_200,
            ConsolePort::Uart { baud, .. } => *baud,
        }
    }
}

/// The console ports of a build, the USB first
pub fn console_ports(r: &ResolvedSpec) -> Vec<ConsolePort> {
    let mut ports = Vec::new();
    if r.has_feature("with-serial-usb")
        && let Some(usb) = r.board.usb
    {
        ports.push(ConsolePort::Usb(usb));
    }
    for port in [1u8, 2] {
        if r.has_feature(&format!("with-serial-port-{port}")) {
            let baud = r.scalar(&format!("SERIAL_PORT{port}_BAUD_RATE")).map(|b| b as u32).unwrap_or(115_200);
            ports.push(ConsolePort::Uart { port, baud });
        }
    }
    ports
}

/// The commands of a G-code script, one per line: comments (`;` and `(…)`) and blank lines out
pub fn script_commands(script: &str) -> Vec<String> {
    script
        .lines()
        .map(|line| {
            let line = line.split(';').next().unwrap_or("");
            let mut out = String::new();
            let mut depth = 0;
            for c in line.chars() {
                match c {
                    '(' => depth += 1,
                    ')' if depth > 0 => depth -= 1,
                    _ if depth == 0 => out.push(c),
                    _ => {}
                }
            }
            out.split_whitespace().collect::<Vec<_>>().join(" ")
        })
        .filter(|l| !l.is_empty())
        .collect()
}

/// A command and its words: `M92 X80 Y80` → (`M92`, {X: 80, Y: 80})
pub fn parse_command(line: &str) -> Option<(String, BTreeMap<char, f64>)> {
    let mut parts = line.split_whitespace();
    let code = parts.next()?.to_ascii_uppercase();
    let letter = code.chars().next()?;
    if !matches!(letter, 'G' | 'M') || code[1..].parse::<f64>().is_err() {
        return None;
    }
    let mut words = BTreeMap::new();
    for part in parts {
        let mut chars = part.chars();
        let Some(letter) = chars.next().filter(|c| c.is_ascii_alphabetic()) else { continue };
        if let Ok(value) = chars.as_str().parse::<f64>() {
            words.insert(letter.to_ascii_uppercase(), value);
        }
    }
    Some((code, words))
}

/// The settings `M503` reported: the words of each command
pub type Report = BTreeMap<String, BTreeMap<char, f64>>;

/// Reads the reply of `M503` (`echo:  M92 E400.0 X80.0 …` lines; `M220 S100 ; M221 S100` gives
/// both)
pub fn parse_report<S: AsRef<str>>(lines: &[S]) -> Report {
    let mut report = Report::new();
    for line in lines {
        let text = match classify(line.as_ref()) {
            Reply::Echo(text) | Reply::Other(text) => text,
            _ => continue,
        };
        for part in text.split(';') {
            if let Some((code, mut words)) = parse_command(part.trim()) {
                report.entry(report_key(part, &code, &mut words)).or_default().extend(words);
            }
        }
    }
    report
}

/// Where a command (`command`, its `code` and `words`) goes in a [Report]: its code, but
/// - `M301 E<n>` (the PID of the hot-end of another extruder, `NUM_EXTRUDERS` > 1) apart from the
///   first one's (`M301` or `M301 E0`), its `E` word taken out;
/// - `M593 X` and `M593 Y` (the input shaper of each axis, a line each: the axis a bare word) apart
pub fn report_key(command: &str, code: &str, words: &mut BTreeMap<char, f64>) -> String {
    if code == "M301"
        && let Some(e) = words.remove(&'E')
        && e != 0.0
    {
        return format!("M301 E{}", e);
    }
    if code == "M593"
        && let Some(axis) = command.split_whitespace().skip(1).find(|w| w.eq_ignore_ascii_case("x") || w.eq_ignore_ascii_case("y"))
    {
        return format!("M593 {}", axis.to_ascii_uppercase());
    }
    code.to_string()
}

/// The commands `M503` reports (a setting applied with another command cannot be checked there).
/// `M301` stands for `M301 E<n>` too (see [report_key])
pub const REPORTED: [&str; 17] =
    ["M92", "M203", "M201", "M204", "M205", "M800", "M851", "M218", "M206", "M900", "M907", "M593", "M301", "M304", "M309", "M302", "M200"];

#[derive(Clone, Debug, PartialEq)]
pub struct Check {
    /// `M203` (`M301 E1`: see [report_key])
    pub code: String,
    /// `X`
    pub word: char,
    pub expected: f64,
    /// `None`: not in the report
    pub reported: Option<f64>,
    pub status: CheckStatus,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CheckStatus {
    Same,
    Different,
    /// The report lacks it (the command is not reported by `M503`, or this build lacks it)
    NotReported,
}

/// Compares the settings of a script (`M92 X80 …` lines) with a report of `M503`. Values match
/// within 0.01 % (or 0.0005 absolute): the firmware may keep them in `f32`
pub fn verify(script: &str, report: &Report) -> Vec<Check> {
    let mut checks = Vec::new();
    for command in script_commands(script) {
        let Some((code, mut words)) = parse_command(&command) else { continue };
        if matches!(code.as_str(), "M500" | "M501" | "M502" | "M503") {
            continue;
        }
        let key = report_key(&command, &code, &mut words);
        let reported_words = report.get(&key).filter(|_| REPORTED.contains(&code.as_str()));
        for (word, expected) in words {
            let reported = reported_words.and_then(|w| w.get(&word)).copied();
            let status = match reported {
                None => CheckStatus::NotReported,
                Some(value) if (value - expected).abs() <= (expected.abs() * 1e-4).max(5e-4) => CheckStatus::Same,
                Some(_) => CheckStatus::Different,
            };
            checks.push(Check { code: key.clone(), word, expected, reported, status });
        }
    }
    checks
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Replies of the native simulator (printhor 0.0.5, `native,cartessian-fdm`), 2026-11-30
    const M115: &str = "echo: FIRMWARE_NAME: PrinThor FIRMWARE_VERSION: 0.0.5 FIRMWARE_URL: https://github.com/cbruiz/printhor MACHINE_TYPE: Simulator/debugger MACHINE_BOARD: PC MACHINE_PROCESSOR: aarch64 MACHINE_UUID: 00000000-0000-0000-0000-000000000000 EXTRUDER_COUNT: 1";
    const M503: &str = "echo:; Units in mm
echo:  G21
echo:; Steps per unit:
echo:  M92 E400.0 X80.0 Y80.0 Z400.0
echo:; Maximum feedrates (units/s):
echo:  M203 E250.0 X600.0 Y600.0 Z250.0
echo:; Maximum Acceleration (units/s2):
echo:  M201 E3600.0 X3600.0 Y3600.0 Z3600.0
echo:; Acceleration (units/s2): P<print> R<retract> T<travel> (0 = per axis limits)
echo:  M204 P0.0 R0.0 T0.0
echo:; Advanced: X<max_x_jerk> Y<max_y_jerk> (units/s, corner speed change)
echo:  M205 X5.0 Y5.0
echo:; Jerk (units/s3, S-curve profile):
echo:  M800 E7200.0 X7200.0 Y7200.0 Z7200.0
echo:; Z-Probe Offset (mm):
echo:  M851 X0.0 Y0.0 Z0.0
echo:; Feedrate / Flow percentage:
echo:  M220 S100 ; M221 S100
echo:; Hotend PID settings:
echo:  M301 P21.73 I1.54 D76.55
ok";

    #[test]
    fn replies() {
        assert_eq!(classify("ok"), Reply::Ok);
        assert_eq!(classify("ok T:20"), Reply::Ok);
        assert_eq!(classify("echo:Settings Stored (184 bytes; crc 16944)"), Reply::Echo("Settings Stored (184 bytes; crc 16944)".into()));
        assert_eq!(
            classify("error; { gcode: G0, order_num: 7, line_tag: None } (PowerRequired)"),
            Reply::Error("{ gcode: G0, order_num: 7, line_tag: None } (PowerRequired)".into())
        );
        assert_eq!(classify("error; M42 (NotImplemented)"), Reply::Error("M42 (NotImplemented)".into()));
        assert_eq!(classify("Error:checksum mismatch, Last Line: 1"), Reply::Error("checksum mismatch, Last Line: 1".into()));
        assert_eq!(classify("Resend: 2"), Reply::Resend(2));
        assert_eq!(classify("echo:busy: processing"), Reply::Busy);
        assert_eq!(classify("echo:?L value out of range (0-20)."), Reply::Rejected("L value out of range (0-20).".into()));
        assert_eq!(failure(&["echo:?L value out of range (0-20).", "ok"]), Some("L value out of range (0-20).".into()));
        assert_eq!(failure(&["error; M42 (NotImplemented)"]), Some("M42 (NotImplemented)".into()));
        assert_eq!(
            failure(&["echo:?Position out of reach", "error; { gcode: G30 } (ERR)"]),
            Some("Position out of reach; { gcode: G30 } (ERR)".into())
        );
        assert_eq!(failure(&["echo:Settings Stored (184 bytes; crc 16944)", "ok"]), None);
        assert_eq!(classify("M119 X 0 Y 0 Z 0"), Reply::Other("M119 X 0 Y 0 Z 0".into()));
        // A reply that only starts like "ok"
        assert_eq!(classify("okay"), Reply::Other("okay".into()));
    }

    #[test]
    fn identification() {
        let info = parse_m115(&[M115, "ok"]).unwrap();
        assert!(info.is_printhor());
        assert_eq!(info.version.as_deref(), Some("0.0.5"));
        assert_eq!(info.machine_type.as_deref(), Some("Simulator/debugger"));
        assert_eq!(info.board.as_deref(), Some("PC"));
        assert_eq!(info.processor.as_deref(), Some("aarch64"));
        assert_eq!(info.fields["FIRMWARE_URL"], "https://github.com/cbruiz/printhor");
        assert_eq!(info.fields["EXTRUDER_COUNT"], "1");

        let marlin = parse_m115(&["FIRMWARE_NAME:Marlin 2.1.2.1 (Feb 1 2024) SOURCE_CODE_URL:github.com/MarlinFirmware/Marlin PROTOCOL_VERSION:1.0 MACHINE_TYPE:Ender-3 V2 EXTRUDER_COUNT:1 UUID:cede2a2f"]).unwrap();
        assert!(!marlin.is_printhor());
        assert_eq!(marlin.name, "Marlin");
        assert_eq!(marlin.version.as_deref(), Some("2.1.2.1 (Feb 1 2024)"));
        assert_eq!(marlin.machine_type.as_deref(), Some("Ender-3 V2"));
        assert_eq!(marlin.uuid.as_deref(), Some("cede2a2f"));
        assert_eq!(parse_m115(&["ok"]), None);
    }

    #[test]
    fn fit_to_the_configuration() {
        let catalog = crate::spec::tests::catalog();
        let board = &catalog.boards[0];
        let mut info = parse_m115(&[M115]).unwrap();
        assert_eq!(fit(&info, board, "0.0.5"), Fit::OtherBoard { expected: "TEST_BOARD".into(), found: "PC".into() });
        info.board = Some("TEST_BOARD".into());
        assert_eq!(fit(&info, board, "0.0.5"), Fit::Matches);
        assert_eq!(fit(&info, board, "0.0.6"), Fit::OtherVersion { expected: "0.0.6".into(), found: "0.0.5".into() });
        info.name = "Marlin".into();
        assert!(matches!(fit(&info, board, "0.0.5"), Fit::OtherFirmware(_)));
    }

    #[test]
    fn ports_of_a_build() {
        let catalog = crate::spec::tests::catalog();
        let spec = crate::BuildSpec::new("test", "test_board");
        let r = spec.resolve(&catalog).unwrap();
        // The test profile has no serial feature
        assert!(console_ports(&r).is_empty());
        let usb = ConsolePort::Usb(UsbDevice { vendor_id: 0xc0de, product_id: 0xcafe, reset_interface: false });
        assert_eq!((usb.label(), usb.baud()), ("USB".to_string(), 115_200));
        let uart = ConsolePort::Uart { port: 2, baud: 250_000 };
        assert_eq!(uart.label(), "Serial port 2 (250000 baud)");
    }

    #[test]
    fn scripts() {
        let script = "; Printhor Studio settings\nM92 E400 X80 ; steps\n\n  G1  X10 (move) Y2\nM500 ; save\n";
        assert_eq!(script_commands(script), vec!["M92 E400 X80", "G1 X10 Y2", "M500"]);
        let (code, words) = parse_command("M851 X33 Y-4 Z-4.8").unwrap();
        assert_eq!(code, "M851");
        assert_eq!(words[&'Y'], -4.0);
        assert_eq!(parse_command("; comment"), None);
        assert_eq!(parse_command("X10"), None);
    }

    #[test]
    fn report_and_verification() {
        let lines: Vec<&str> = M503.lines().collect();
        let report = parse_report(&lines);
        assert_eq!(report["M92"][&'X'], 80.0);
        assert_eq!(report["M203"][&'Z'], 250.0);
        assert_eq!(report["M221"][&'S'], 100.0);
        assert_eq!(report["M301"][&'D'], 76.55);
        assert!(!report.contains_key("Jerk"), "comments are not settings");
        assert_eq!(report["M800"][&'Z'], 7200.0);

        let script = "M92 E400 X80 Y80 Z400 ; steps\nM203 E250 X500 Y600 Z250\nM205 X7 Y7 ; corner\nM800 X7200 Z9600\nM851 X0 Y0 Z0.00001\nM500\nM503\n";
        let checks = verify(script, &report);
        let status = |code: &str, word: char| checks.iter().find(|c| c.code == code && c.word == word).map(|c| c.status);
        assert_eq!(status("M92", 'X'), Some(CheckStatus::Same));
        assert_eq!(status("M203", 'X'), Some(CheckStatus::Different));
        assert_eq!(status("M203", 'Y'), Some(CheckStatus::Same));
        assert_eq!(status("M205", 'X'), Some(CheckStatus::Different));
        assert_eq!(status("M800", 'X'), Some(CheckStatus::Same));
        assert_eq!(status("M800", 'Z'), Some(CheckStatus::Different));
        assert_eq!(status("M851", 'Z'), Some(CheckStatus::Same));
        assert!(!checks.iter().any(|c| c.code == "M500" || c.code == "M503"));
        assert_eq!(checks.len(), 4 + 4 + 2 + 2 + 3);

        // The volumetric flow limit (printhor's `M503`, Marlin's format): `L` only, the mode and the
        // diameter are not the script's
        let report = parse_report(&["echo:; Filament settings:", "echo:  M200 S1 D1.75 L14.50"]);
        let checks = verify("M200 L14.5 ; volumetric flow limit\nM500\n", &report);
        assert_eq!(checks.len(), 1);
        assert_eq!((checks[0].code.as_str(), checks[0].word, checks[0].status), ("M200", 'L', CheckStatus::Same));
        assert_eq!(verify("M200 L20\n", &report)[0].status, CheckStatus::Different);

        // Two extruders (printhor's `M503`): the PID of each hot-end apart, and the chamber's
        let report = parse_report(&[
            "echo:  M301 P30.00 I2.000 D80.00",
            "echo:  M301 E1 P21.73 I1.540 D76.55",
            "echo:  M309 P37.04 I1.400 D655.17",
        ]);
        assert_eq!((report["M301"][&'P'], report["M301 E1"][&'P']), (30.0, 21.73));
        assert!(!report["M301 E1"].contains_key(&'E'));
        let checks = verify("M301 P30 I2 D80\nM301 E0 D80\nM301 E1 P21.73\nM309 D655.17\n", &report);
        assert!(checks.iter().all(|c| c.status == CheckStatus::Same), "{checks:?}");
        assert_eq!(checks.len(), 6);
    }
}
