//! The one tool the sandbox does not hold: the C/C++ compiler and linker of the system. Rust links
//! the build scripts and proc-macros of the firmware with it, and some of them compile C. It is
//! installed system wide by the user, so the helper only looks for it and, when it is missing, says
//! how to install it:
//!
//! - Linux: gcc (`cc`), from the distribution (`build-essential`, `gcc`, `base-devel`...);
//! - macOS: the Command Line Developer Tools (`xcode-select --install`);
//! - Windows: the Microsoft C++ Build Tools (MSVC and the Windows SDK), which the MSVC Rust
//!   toolchain of the sandbox links with.

use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

use studio_core::helper::CCompiler;
use studio_core::t;

/// Why a firmware build needs the C compiler and linker of this computer, and why the sandbox
/// cannot bring it
pub fn reason() -> String {
    let (linker, what) = match std::env::consts::OS {
        "macos" => (
            t!("`cc`/`ld` of the Command Line Developer Tools"),
            t!("Apple distributes them, with the macOS SDK, only through its own installer"),
        ),
        "windows" => (
            t!("`link.exe` of MSVC"),
            t!("Microsoft distributes MSVC and the Windows SDK, under its license, only through the Visual Studio installer"),
        ),
        _ => (
            t!("`cc` (gcc)"),
            t!("it is built against the C library and headers of your distribution, so it comes from its packages"),
        ),
    };
    t!(
        "Why it is needed: the firmware itself is linked for the board by Rust's own linker, but before that cargo \
         compiles and runs programs on this computer: the build scripts (`build.rs`) and the procedural macros of \
         the firmware and its crates (Embassy, defmt, printhor's macros). Rust links those host programs with the \
         system linker, {linker}, and some crates also compile C code with the system C compiler. Without it every \
         build fails at once (\"linker not found\"). Why it is not in the sandbox: {what}, so it must be installed \
         system wide, once.",
        linker = linker,
        what = what
    )
}

/// Looks for the C compiler of this computer (its texts in the current language)
pub fn detect() -> CCompiler {
    let mut c = detect_here();
    explain(&mut c);
    c
}

/// Fills why the compiler is needed and, when it is missing, how to install it (in the current
/// language: [studio_core::i18n::with_lang])
pub fn explain(c: &mut CCompiler) {
    c.reason = reason();
    c.instructions = if c.found { Vec::new() } else { instructions() };
}

/// How to install the C compiler on this computer
pub fn instructions() -> Vec<String> {
    match std::env::consts::OS {
        "macos" => macos_instructions(),
        "windows" => windows_instructions(),
        "linux" => linux_instructions(&std::fs::read_to_string("/etc/os-release").unwrap_or_default()),
        _ => vec![t!("Install a C compiler that provides `cc` (gcc or clang) with the package manager of your system.")],
    }
}

fn detect_here() -> CCompiler {
    match std::env::consts::OS {
        "macos" => detect_macos(),
        "windows" => detect_windows(),
        _ => detect_unix(Vec::new()),
    }
}

/// One line of what a program prints (`--version`), when it runs
fn first_line(program: impl AsRef<std::ffi::OsStr>, args: &[&str]) -> Option<String> {
    let output = Command::new(program).args(args).stdin(Stdio::null()).stderr(Stdio::null()).output().ok()?;
    if !output.status.success() {
        return None;
    }
    String::from_utf8_lossy(&output.stdout).lines().map(str::trim).find(|l| !l.is_empty()).map(str::to_string)
}

fn missing(instructions: Vec<String>) -> CCompiler {
    CCompiler { found: false, name: None, reason: String::new(), instructions }
}

/// Linux and other Unix systems: Rust links with `cc`
fn detect_unix(instructions: Vec<String>) -> CCompiler {
    match first_line("cc", &["--version"]) {
        Some(version) => CCompiler { found: true, name: Some(format!("cc: {version}")), ..Default::default() },
        None => missing(instructions),
    }
}

/// The install command of gcc for the distribution `/etc/os-release` describes
pub fn linux_instructions(os_release: &str) -> Vec<String> {
    let field = |key: &str| {
        os_release
            .lines()
            .find_map(|l| l.strip_prefix(key)?.strip_prefix('='))
            .map(|v| v.trim().trim_matches('"').to_ascii_lowercase())
            .unwrap_or_default()
    };
    let ids: Vec<String> = std::iter::once(field("ID")).chain(field("ID_LIKE").split_whitespace().map(String::from)).collect();
    let is = |names: &[&str]| ids.iter().any(|id| names.contains(&id.as_str()));
    let command = if is(&["debian", "ubuntu", "linuxmint", "pop", "raspbian", "elementary", "kali"]) {
        Some("sudo apt update && sudo apt install build-essential")
    } else if is(&["fedora", "rhel", "centos", "rocky", "almalinux", "amzn"]) {
        Some("sudo dnf install gcc")
    } else if is(&["arch", "manjaro", "endeavouros"]) {
        Some("sudo pacman -S --needed base-devel")
    } else if is(&["opensuse", "opensuse-leap", "opensuse-tumbleweed", "suse", "sles"]) {
        Some("sudo zypper install gcc")
    } else if is(&["alpine"]) {
        Some("sudo apk add build-base")
    } else if is(&["void"]) {
        Some("sudo xbps-install -S base-devel")
    } else {
        None
    };
    let mut steps = vec![match command {
        Some(command) => t!("Install gcc, the C compiler and linker Rust needs: `{command}`", command = command),
        None => t!(
            "Install gcc, the C compiler and linker Rust needs, with the package manager of your distribution \
             (the package that provides `cc`)."
        ),
    }];
    steps.push(t!("Then build again: the helper looks for it before every build."));
    steps
}

fn macos_instructions() -> Vec<String> {
    vec![
        t!("Install Apple's Command Line Developer Tools (clang and the linker Rust needs): run `xcode-select --install` \
         and accept the dialog."),
        t!("A full Xcode works too: open it once to finish its setup (and accept its license with \
         `sudo xcodebuild -license accept`)."),
        t!("Then build again: the helper looks for them before every build."),
    ]
}

fn detect_macos() -> CCompiler {
    // `/usr/bin/clang` exists without the tools (it only offers to install them): ask xcode-select
    let developer = first_line("xcode-select", &["-p"]).map(PathBuf::from).filter(|p| p.is_dir());
    match developer {
        Some(dir) => match first_line("clang", &["--version"]) {
            Some(version) => CCompiler { found: true, name: Some(format!("{version} ({})", dir.display())), ..Default::default() },
            // Xcode installed but its license not accepted, or a broken installation
            None => missing(macos_instructions()),
        },
        None => missing(macos_instructions()),
    }
}

fn windows_instructions() -> Vec<String> {
    vec![
        t!("Install the Microsoft C++ Build Tools (MSVC and the Windows SDK, which Rust links with). In a terminal: \
         `winget install --id Microsoft.VisualStudio.2022.BuildTools --override \"--wait --passive --add \
         Microsoft.VisualStudio.Workload.VCTools --includeRecommended\"`"),
        t!("Or download them from https://visualstudio.microsoft.com/visual-cpp-build-tools/ and pick the \
         \"Desktop development with C++\" workload (a Visual Studio with that workload works too)."),
        t!("Then build again: the helper looks for them before every build."),
    ]
}

/// The MSVC C++ tools, found by `vswhere` (Visual Studio 2017 and later) or a `cl.exe` in `PATH`
/// (a developer prompt)
fn detect_windows() -> CCompiler {
    let roots = ["ProgramFiles(x86)", "ProgramFiles"].iter().filter_map(std::env::var_os).map(PathBuf::from);
    for root in roots {
        let vswhere = root.join("Microsoft Visual Studio").join("Installer").join("vswhere.exe");
        if !vswhere.is_file() {
            continue;
        }
        let args = [
            "-latest",
            "-products",
            "*",
            "-requires",
            "Microsoft.VisualStudio.Component.VC.Tools.x86.x64",
            "-property",
            "installationPath",
        ];
        if let Some(path) = first_line(&vswhere, &args).filter(|p| Path::new(p).is_dir()) {
            return CCompiler { found: true, name: Some(format!("MSVC ({path})")), ..Default::default() };
        }
    }
    let in_path = std::env::var_os("PATH")
        .map(|p| std::env::split_paths(&p).map(|d| d.join("cl.exe")).find(|cl| cl.is_file()))
        .unwrap_or_default();
    match in_path {
        Some(cl) => CCompiler { found: true, name: Some(format!("MSVC ({})", cl.display())), ..Default::default() },
        None => missing(windows_instructions()),
    }
}

/// One line for an error answer or the terminal
pub fn summary(c: &CCompiler) -> String {
    match (&c.found, &c.name) {
        (true, Some(name)) => name.clone(),
        (true, None) => t!("found"),
        (false, _) => match std::env::consts::OS {
            "macos" => t!("the Command Line Developer Tools (C compiler and linker) are not installed"),
            "windows" => t!("the Microsoft C++ Build Tools (MSVC: C compiler and linker) are not installed"),
            _ => t!("no C compiler (gcc, `cc`) is installed"),
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_distributions() {
        let ubuntu = "NAME=\"Ubuntu\"\nID=ubuntu\nID_LIKE=debian\n";
        assert!(linux_instructions(ubuntu)[0].contains("apt install build-essential"));
        let rocky = "ID=\"rocky\"\nID_LIKE=\"rhel centos fedora\"\n";
        assert!(linux_instructions(rocky)[0].contains("dnf install gcc"));
        assert!(linux_instructions("ID=endeavouros\nID_LIKE=arch\n")[0].contains("pacman"));
        assert!(linux_instructions("ID=opensuse-tumbleweed\nID_LIKE=\"opensuse suse\"\n")[0].contains("zypper"));
        assert!(linux_instructions("ID=alpine\n")[0].contains("apk add build-base"));
        let unknown = linux_instructions("ID=nixos\n");
        assert!(unknown[0].contains("package manager") && !unknown[0].contains("sudo"));
    }

    #[test]
    fn detects_this_computer() {
        // The tests are built with a linker, so the compiler of this computer is there
        let c = detect();
        assert!(c.found, "{c:?}");
        assert!(c.name.is_some() && c.instructions.is_empty());
        assert!(c.reason.contains("build scripts") && c.reason.contains("system wide"));
        assert!(!macos_instructions().is_empty() && windows_instructions()[0].contains("winget"));
    }
}
