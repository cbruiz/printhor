//! picotool, the RP2040 tool, run by the helper: the one of its sandbox (downloaded on first use),
//! or the one in `PATH` with `--system-toolchain`.
//!
//! - [Picotool::reboot_to_bootsel]: a running printhor restarts in the UF2 boot loader of the
//!   RP2040 through the reset interface of its USB device (VID:PID of the board, `c0de:cafe`);
//! - [Picotool::load]: that reboot when needed, then the ELF is written, verified and started
//!   (`picotool load -v -x`). No button to press, no drive to pick.
//!
//! It follows `hwi-boards/printhor-hwi_rp_2040/flash-picotool.sh`: `picotool load -f` cannot do
//! it in one step (it waits for a BOOTSEL device with the serial number of the application, and the
//! ROM has its own), and `picotool reboot -f` may not return on macOS when the firmware reboots
//! before completing the request, so it is bounded and then the boot loader is waited for.

use std::ffi::OsString;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

use studio_core::catalog::UsbDevice;
use studio_core::t;

use crate::sandbox::{Log, Sandbox, run_logged_for};

/// How long `picotool reboot -f` may take before it is stopped
const REBOOT_TIMEOUT: Duration = Duration::from_secs(5);
/// How long the boot loader may take to appear after the reboot
const BOOTSEL_WAIT: Duration = Duration::from_secs(10);
/// Writing and verifying 2 MB takes about 10 s
const LOAD_TIMEOUT: Duration = Duration::from_secs(120);

/// What to do when no board shows up in BOOTSEL mode
pub fn bootsel_by_hand() -> String {
    t!("No RP2040 in BOOTSEL mode. Check the USB cable; a board running another firmware (or \
     none) must be put in BOOTSEL mode by hand once: hold BOOT, press and release RESET, release BOOT.")
}

#[derive(Clone, Debug)]
pub struct Picotool {
    program: PathBuf,
    env: Vec<(OsString, OsString)>,
}

impl Picotool {
    /// The picotool of the sandbox (which must be downloaded: [Sandbox::ensure_picotool])
    pub fn of(sandbox: &Sandbox) -> Self {
        Picotool { program: sandbox.picotool(), env: sandbox.env_vars() }
    }

    /// The picotool in `PATH`
    pub fn system() -> Self {
        Picotool { program: PathBuf::from(format!("picotool{}", std::env::consts::EXE_SUFFIX)), env: Vec::new() }
    }

    pub fn program(&self) -> &Path {
        &self.program
    }

    fn command(&self, args: &[&str]) -> Command {
        let mut command = Command::new(&self.program);
        command.args(args).envs(self.env.iter().map(|(k, v)| (k, v))).stdin(Stdio::null());
        command
    }

    /// `picotool version` (`picotool v2.3.1 (Darwin, AppleClang 17.0.0, Release)`), when it runs
    pub fn version(&self) -> Option<String> {
        let output = self.command(&["version"]).stderr(Stdio::null()).output().ok()?;
        if !output.status.success() {
            return None;
        }
        String::from_utf8_lossy(&output.stdout).lines().map(str::trim).find(|l| !l.is_empty()).map(str::to_string)
    }

    /// A board is in BOOTSEL mode (`picotool info` only succeeds then)
    pub fn in_bootsel(&self) -> bool {
        self.command(&["info"]).stdout(Stdio::null()).stderr(Stdio::null()).status().is_ok_and(|s| s.success())
    }

    /// Reboots a running printhor into BOOTSEL mode through its USB reset interface, and waits for
    /// the boot loader. Nothing to do when a board already is in BOOTSEL mode
    pub fn reboot_to_bootsel(&self, usb: UsbDevice, log: &Log) -> Result<(), String> {
        if self.in_bootsel() {
            log(&t!("A board is in BOOTSEL mode already."));
            return Ok(());
        }
        if !usb.reset_interface {
            return Err(bootsel_by_hand());
        }
        let (vid, pid) = (format!("{:#06x}", usb.vendor_id), format!("{:#06x}", usb.product_id));
        log(&t!("Rebooting the board ({vid}:{pid}) into BOOTSEL mode...", vid = vid, pid = pid));
        let mut args = vec!["reboot", "-u", "-f", "--vid", &vid, "--pid", &pid];
        // Windows needs to be told that a custom VID:PID is an RP2040
        if cfg!(windows) {
            args.push("--rp2040");
        }
        // Its failure says little (it may not return although the board rebooted): the boot loader
        // showing up is what counts
        if let Err(e) = run_logged_for(self.command(&args), log, Some(REBOOT_TIMEOUT)) {
            log(&format!("({e})"));
        }
        let start = Instant::now();
        while start.elapsed() < BOOTSEL_WAIT {
            if self.in_bootsel() {
                log(&t!("The board is in BOOTSEL mode."));
                return Ok(());
            }
            std::thread::sleep(Duration::from_millis(500));
        }
        Err(bootsel_by_hand())
    }

    /// Writes, verifies and starts a firmware (after rebooting a running printhor into BOOTSEL
    /// mode): its ELF, or a raw binary at `bin_base` (a published build). Its progress bars are
    /// logged once done
    pub fn load(&self, image: &Path, bin_base: Option<u32>, usb: Option<UsbDevice>, log: &Log) -> Result<(), String> {
        let log: Log = {
            let log = log.clone();
            std::sync::Arc::new(move |line: &str| {
                if !is_progress(line) || line.ends_with("100%") {
                    log(line);
                }
            })
        };
        let log = &log;
        match usb {
            Some(usb) => self.reboot_to_bootsel(usb, log)?,
            None if self.in_bootsel() => {}
            None => return Err(bootsel_by_hand()),
        }
        let path = image.to_string_lossy();
        let base = bin_base.map(|base| format!("{base:#010x}"));
        let mut args = vec!["load", "-v", "-x", "-t", if base.is_some() { "bin" } else { "elf" }, &path];
        if let Some(base) = &base {
            args.extend(["-o", base]);
        }
        log(&format!("$ picotool {}", args.join(" ")));
        run_logged_for(self.command(&args), log, Some(LOAD_TIMEOUT))
    }
}

/// A progress bar of picotool (`Loading into Flash:   [=====     ]  53%`)
fn is_progress(line: &str) -> bool {
    line.contains('[') && line.ends_with('%')
}

#[cfg(test)]
mod tests {
    #[test]
    fn progress_bars() {
        assert!(super::is_progress("Verifying Flash:      [===============               ]  53%"));
        assert!(!super::is_progress("The device was rebooted to start the application."));
    }
}
