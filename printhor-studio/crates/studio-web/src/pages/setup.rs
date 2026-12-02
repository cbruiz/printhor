//! The build by hand, from a clean computer: a folded guide with every step to install the stack
//! the generated `cargo build` needs (the system C compiler and linker, git, rustup, the toolchain
//! of the checkout and the target of the board, the sources), for Linux, macOS and Windows.

use leptos::prelude::*;

use crate::app::{CodeBlock, use_studio};
use crate::glue;
use studio_core::spec::Shell;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Os {
    Linux,
    MacOs,
    Windows,
}

impl Os {
    const ALL: [Os; 3] = [Os::Linux, Os::MacOs, Os::Windows];

    fn label(self) -> &'static str {
        match self {
            Os::Linux => "Linux",
            Os::MacOs => "macOS",
            Os::Windows => "Windows",
        }
    }

    /// The system of the browser, the first guess
    fn detect() -> Os {
        match glue::host_os().as_str() {
            "windows" => Os::Windows,
            "macos" => Os::MacOs,
            _ => Os::Linux,
        }
    }
}

/// One step: a title, what it does and why, and the commands
struct SetupStep {
    title: String,
    text: String,
    code: String,
    file_name: Option<&'static str>,
}

/// What the steps depend on: the board and the build of the configuration, the checkout of the
/// catalog
struct Context {
    target: String,
    mcu: String,
    artifact: String,
    powershell: String,
    /// The binary image is made by hand too (`rust-objcopy`): its PowerShell commands
    bin: Option<String>,
    source: String,
    git_rev: Option<String>,
}

const REPOSITORY: &str = "https://github.com/cbruiz/printhor.git";

fn steps(os: Os, c: &Context) -> Vec<SetupStep> {
    let mut steps = Vec::new();

    // 1. The C compiler and linker of the system, and git
    steps.push(match os {
        Os::Linux => SetupStep {
            title: t!("System packages: C compiler, linker, git and curl"),
            text: t!("Rust links the build scripts of the dependencies with the C compiler and linker of the system (`cc`). \
                 Run the line of your distribution (it asks for your password: `sudo`)."),
            code: "# Debian, Ubuntu, Linux Mint, Raspberry Pi OS\n\
                   sudo apt update && sudo apt install -y build-essential git curl\n\
                   \n\
                   # Fedora, RHEL, Rocky, AlmaLinux\n\
                   sudo dnf install -y gcc git curl\n\
                   \n\
                   # Arch Linux, Manjaro, EndeavourOS\n\
                   sudo pacman -S --needed base-devel git curl\n\
                   \n\
                   # openSUSE\n\
                   sudo zypper install -y gcc git curl"
                .into(),
            file_name: None,
        },
        Os::MacOs => SetupStep {
            title: t!("Apple's Command Line Developer Tools: compiler, linker and git"),
            text: t!("Rust links with the system linker, which comes with Apple's Command Line Developer Tools (clang, ld and git; \
                 Xcode is not needed). The first command opens a dialog: accept it and wait for the download. If it says the \
                 tools are already installed, go on. The second one prints their folder when they are installed."),
            code: "xcode-select --install\nxcode-select -p".into(),
            file_name: None,
        },
        Os::Windows => SetupStep {
            title: t!("Microsoft C++ Build Tools and Git"),
            text: t!("The Rust toolchain for Windows (MSVC) links with the Microsoft C++ Build Tools: the C++ compiler, the \
                 linker and the Windows SDK (about 6 GB). Run these lines in PowerShell (winget comes with Windows 10 and 11) \
                 and accept the administrator prompts. Without winget: download \"Build Tools for Visual Studio\" from \
                 visualstudio.microsoft.com/downloads, check \"Desktop development with C++\", and Git from git-scm.com."),
            code: "winget install --id Microsoft.VisualStudio.2022.BuildTools -e --override \"--wait --passive --add Microsoft.VisualStudio.Workload.VCTools --includeRecommended\"\n\
                   winget install --id Git.Git -e"
                .into(),
            file_name: None,
        },
    });

    // 2. rustup, cargo and rustc
    steps.push(match os {
        Os::Linux | Os::MacOs => SetupStep {
            title: t!("Rust: rustup, cargo and rustc"),
            text: t!("rustup installs and updates the Rust toolchains, in your home folder (~/.rustup and ~/.cargo, without \
                 administrator rights). The second line loads it in this terminal (new terminals get it from the shell \
                 profile). Do not use the Rust of the distribution or Homebrew (`apt install rustc`, `brew install rust`): \
                 it has no rustup, so it cannot add the target of the board, and it is usually older than the 1.99 printhor \
                 needs. Remove it first if you have it."),
            code: "curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- -y\n\
                   . \"$HOME/.cargo/env\"\n\
                   rustup --version"
                .into(),
            file_name: None,
        },
        Os::Windows => SetupStep {
            title: t!("Rust: rustup, cargo and rustc"),
            text: t!("rustup installs and updates the Rust toolchains, in your user folder (%USERPROFILE%\\.rustup and \
                 %USERPROFILE%\\.cargo). Once installed, close PowerShell and open a new one, so that it finds cargo, then \
                 check it with the last line. Without winget: run rustup-init.exe (64 bits) from rustup.rs and accept the \
                 default installation."),
            code: "winget install --id Rustlang.Rustup -e\n\n# In a new PowerShell window:\nrustup --version".into(),
            file_name: None,
        },
    });

    // 3. The sources
    let checkout = match &c.git_rev {
        Some(rev) => t!(
            " This studio's catalog comes from printhor {version} (commit {rev}): another version may have other features \
             or parameters. To build exactly that one, run also `git checkout {rev}` (if that commit is published).",
            version = c.source,
            rev = rev
        ),
        None => String::new(),
    };
    steps.push(SetupStep {
        title: t!("The printhor sources"),
        text: format!(
            "{}{}",
            match os {
                Os::Windows => t!("Clone the repository in a short path (cargo builds deep folders: C:\\src avoids the \
                     path length limit of Windows) and enter the printhor/ directory, the firmware crate. The next steps \
                     and the build run from there."),
                _ => t!("Clone the repository and enter the printhor/ directory, the firmware crate. The next steps and \
                     the build run from there."),
            },
            checkout
        ),
        code: match os {
            Os::Windows => format!(
                "git config --global core.longpaths true\nmkdir C:\\src -Force; cd C:\\src\ngit clone {REPOSITORY}\ncd printhor\\printhor"
            ),
            _ => format!("git clone {REPOSITORY}\ncd printhor/printhor"),
        },
        file_name: None,
    });

    // 4. The toolchain of the checkout and the target of the board
    steps.push(SetupStep {
        title: t!("The toolchain of the checkout and the target of the board"),
        text: t!(
            "In printhor/, the rust-toolchain.toml of the checkout selects the toolchain (the stable channel, with rustfmt \
             and rustc-dev): the first line installs it. The second one adds the standard library of the instruction set of \
             the board ({mcu}: {target}). The last one must print 1.99 or newer (otherwise: `rustup update`).",
            mcu = c.mcu,
            target = c.target
        ),
        code: format!("rustup toolchain install\nrustup target add {}\nrustc --version", c.target),
        file_name: None,
    });
    if c.bin.is_some() {
        steps.push(SetupStep {
            title: t!("The tools of the binary image: llvm-tools and cargo-binutils"),
            text: t!("The binary image (firmware.bin) is made from the ELF with rust-objcopy: llvm-tools is the LLVM of the \
                 toolchain, cargo-binutils its commands (`rust-objcopy`, `cargo size`...). The second line compiles it: a \
                 couple of minutes."),
            code: "rustup component add llvm-tools\ncargo install cargo-binutils".into(),
            file_name: None,
        });
    }

    // 5. The build
    steps.push(SetupStep {
        title: t!("The build"),
        text: match os {
            Os::Windows => t!(
                "From printhor\\printhor, run the build in PowerShell with these lines (the command line below is for \
                 POSIX shells: Linux, macOS, Git Bash or WSL). The first build downloads and compiles every dependency: \
                 several minutes. The firmware is the ELF ..\\target\\{artifact} (the target folder of the checkout \
                 root): load it on the Flash step.",
                artifact = c.artifact.replace('/', "\\")
            ),
            _ => t!(
                "From printhor/, run the command line below (Command line). The first build downloads and compiles every \
                 dependency: several minutes. The firmware is the ELF ../target/{artifact} (the target folder of the \
                 checkout root): load it on the Flash step.",
                artifact = c.artifact
            ),
        },
        code: match (os, &c.bin) {
            (Os::Windows, Some(bin)) => format!("{}\n\n{}", c.powershell, bin),
            (Os::Windows, None) => c.powershell.clone(),
            _ => String::new(),
        },
        file_name: match os {
            Os::Windows => Some("build.ps1"),
            _ => None,
        },
    });

    // 6. Optional: a debug probe and the serial console
    steps.push(match os {
        Os::Linux => SetupStep {
            title: t!("Optional: probe-rs (debug probe) and the serial port"),
            text: t!("Only to flash with a debug probe (ST-Link, J-Link, CMSIS-DAP) instead of the SD card or the USB drive: \
                 probe-rs, and the udev rules that let you use the probe without root. The last line gives you access to \
                 the serial ports (the console), in the `dialout` group (`uucp` on Arch): log out and in again for it to \
                 take effect."),
            code: "curl --proto '=https' --tlsv1.2 -LsSf https://github.com/probe-rs/probe-rs/releases/latest/download/probe-rs-tools-installer.sh | sh\n\
                   sudo curl -fsSL -o /etc/udev/rules.d/69-probe-rs.rules https://probe.rs/files/69-probe-rs.rules\n\
                   sudo udevadm control --reload && sudo udevadm trigger\n\
                   sudo usermod -aG dialout \"$USER\""
                .into(),
            file_name: None,
        },
        Os::MacOs => SetupStep {
            title: t!("Optional: probe-rs (debug probe)"),
            text: t!("Only to flash with a debug probe (ST-Link, J-Link, CMSIS-DAP) instead of the SD card or the USB drive."),
            code: "curl --proto '=https' --tlsv1.2 -LsSf https://github.com/probe-rs/probe-rs/releases/latest/download/probe-rs-tools-installer.sh | sh".into(),
            file_name: None,
        },
        Os::Windows => SetupStep {
            title: t!("Optional: probe-rs (debug probe)"),
            text: t!("Only to flash with a debug probe (ST-Link, J-Link, CMSIS-DAP) instead of the SD card or the USB drive. \
                 If PowerShell refuses to run the installer, allow the scripts of your user first (first line)."),
            code: "Set-ExecutionPolicy RemoteSigned -Scope CurrentUser\n\
                   irm https://github.com/probe-rs/probe-rs/releases/latest/download/probe-rs-tools-installer.ps1 | iex"
                .into(),
            file_name: None,
        },
    });
    steps
}

/// The folded guide, before the generated command line
#[component]
pub fn BuildSetupGuide(
    /// The binary image is made by hand too: its tools and commands
    #[prop(into)]
    bin: Signal<bool>,
) -> impl IntoView {
    let studio = use_studio();
    let os = RwSignal::new(Os::detect());
    let context = move || {
        let catalog = studio.catalog.get()?;
        studio.with_resolved(|r| Context {
            target: r.board.target.clone(),
            mcu: r.board.mcu.clone(),
            artifact: r.artifact_path(),
            powershell: r.command_line_powershell().unwrap_or_else(|e| format!("# {e}")),
            bin: bin.get().then(|| r.bin_commands(Shell::PowerShell)),
            source: catalog.source.version.clone(),
            git_rev: catalog.source.git_rev.as_ref().map(|rev| rev.chars().take(10).collect()),
        })
    };

    view! {
        <details class="setup-guide">
            <summary>{t!("Installing everything needed to build (Linux, macOS, Windows)")}</summary>
            <p class="muted small">
                {t!("Step by step from a computer without development tools: the C compiler and linker of the system, git, \
                 Rust (rustup) with the toolchain of the checkout and the target of this board, and the printhor sources. \
                 Done once: later builds only need the command line.")}
            </p>
            <div class="segmented setup-os" role="group" aria-label=t!("Operating system")>
                {Os::ALL
                    .into_iter()
                    .map(|o| {
                        view! {
                            <button
                                class:active=move || os.get() == o
                                aria-pressed=move || (os.get() == o).to_string()
                                on:click=move |_| os.set(o)
                            >
                                {o.label()}
                            </button>
                        }
                    })
                    .collect_view()}
            </div>
            {move || {
                context().map(|c| {
                    let os = os.get();
                    let shell = if os == Os::Windows { "PowerShell" } else { "Terminal" };
                    view! {
                        <ol class="setup-steps">
                            {steps(os, &c)
                                .into_iter()
                                .map(|s| {
                                    let code = (!s.code.is_empty()).then(|| {
                                        let title = shell.to_string();
                                        match s.file_name {
                                            Some(name) => view! { <CodeBlock title=title text=s.code file_name=name /> }.into_any(),
                                            None => view! { <CodeBlock title=title text=s.code /> }.into_any(),
                                        }
                                    });
                                    view! {
                                        <li>
                                            <h3 class="setup-step-title">{s.title}</h3>
                                            <p class="muted small">{s.text}</p>
                                            {code}
                                        </li>
                                    }
                                })
                                .collect_view()}
                        </ol>
                    }
                })
            }}
        </details>
    }
}
