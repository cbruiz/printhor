//! `studio-helper [--printhor <dir>] [--port N] [--allow-origin <origin>]... [--token <t> | --new-token]
//!                [--target-dir <dir>] [--sandbox <dir> | --system-toolchain] [--setup]
//!                [--usage] [--clean <toolchains,builds,sources|all>]`
//!
//! The local build helper of Printhor Studio. It listens on `127.0.0.1` only, prints its token
//! (saved in `<target dir>/helper-token`, so the web app stays paired across restarts) and builds
//! the firmware of the printhor checkout it sits in (or `--printhor <dir>`).
//!
//! Its tools come from its sandbox (`~/.printhor-studio`, `%LOCALAPPDATA%\printhor-studio` on
//! Windows, `$PRINTHOR_STUDIO_HOME` or `--sandbox <dir>`). It installs nothing when it starts: only
//! when the studio asks for something that needs it (rustup, the toolchain of the checkout and the
//! board's target with a build, picotool with a flash over USB). `--setup` installs everything (all the targets of the catalog too) and exits.
//! `--system-toolchain` uses the tools in `PATH` instead. The C compiler and linker of the system
//! are checked at start, with the steps to install them when missing.
//!
//! The builds go to the sandbox too (`builds/<checkout>-<hash>/<board>`), and so does the token.
//! `--usage` tells how much disk the sandbox takes and which part takes it; `--clean <parts>`
//! empties some of them (`toolchains`, `builds`, `sources`, or `all`), with no helper running.

use std::ffi::OsString;
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::Arc;

use studio_core::helper::{DEFAULT_PORT, SANDBOX_PARTS, SandboxUsage, human_size};
use studio_extract::default_printhor_dir;
use studio_helper::sandbox::{Log, Sandbox};
use studio_helper::security::{is_valid_token, load_or_create_token, normalize_origin};
use studio_helper::system;
use studio_helper::{AppState, Config, DEFAULT_ORIGINS, router};

const USAGE: &str = "usage: studio-helper [--printhor <dir>] [--port N] [--allow-origin <origin>]... \
                     [--token <t> | --new-token] [--target-dir <dir>] [--sandbox <dir> | --system-toolchain] [--setup] [--usage] [--clean <toolchains,builds,sources|all>]";

#[tokio::main]
async fn main() -> ExitCode {
    let mut printhor: Option<PathBuf> = None;
    let mut port = DEFAULT_PORT;
    let mut origins: Vec<String> = DEFAULT_ORIGINS.iter().map(|o| o.to_string()).collect();
    let mut token: Option<String> = None;
    let mut new_token = false;
    let mut target_root: Option<PathBuf> = None;
    let mut sandbox_dir: Option<PathBuf> = None;
    let mut system_toolchain = false;
    let mut setup_only = false;
    let mut show_usage = false;
    let mut clean: Vec<String> = Vec::new();
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--printhor" => printhor = args.next().map(PathBuf::from),
            "--port" => match args.next().and_then(|p| p.parse().ok()) {
                Some(p) => port = p,
                None => {
                    eprintln!("--port needs a number\n{USAGE}");
                    return ExitCode::from(2);
                }
            },
            "--allow-origin" => match args.next() {
                Some(origin) if origin.contains("://") => origins.push(normalize_origin(&origin)),
                _ => {
                    eprintln!("--allow-origin needs an origin such as https://example.org\n{USAGE}");
                    return ExitCode::from(2);
                }
            },
            "--token" => token = args.next(),
            "--new-token" => new_token = true,
            "--target-dir" => target_root = args.next().map(PathBuf::from),
            "--sandbox" => match args.next() {
                Some(dir) => sandbox_dir = Some(PathBuf::from(dir)),
                None => {
                    eprintln!("--sandbox needs a directory\n{USAGE}");
                    return ExitCode::from(2);
                }
            },
            "--system-toolchain" => system_toolchain = true,
            "--setup" => setup_only = true,
            "--usage" => show_usage = true,
            "--clean" => {
                let parts: Vec<String> = args.next().unwrap_or_default().split(',').map(|p| p.trim().to_string()).collect();
                for part in parts {
                    match part.as_str() {
                        "all" => clean.extend(SANDBOX_PARTS.iter().map(|p| p.to_string())),
                        p if SANDBOX_PARTS.contains(&p) => clean.push(part),
                        _ => {
                            eprintln!("--clean takes {} or all, separated by commas\n{USAGE}", SANDBOX_PARTS.join(", "));
                            return ExitCode::from(2);
                        }
                    }
                }
            }
            "-h" | "--help" => {
                println!("{USAGE}");
                return ExitCode::SUCCESS;
            }
            other => {
                eprintln!("unexpected argument `{other}`\n{USAGE}");
                return ExitCode::from(2);
            }
        }
    }
    let Some(printhor) = printhor.or_else(default_printhor_dir) else {
        eprintln!("no printhor checkout found: pass --printhor <dir>");
        return ExitCode::from(2);
    };
    if !studio_extract::is_checkout(&printhor) {
        eprintln!("{} is not a printhor checkout", printhor.display());
        return ExitCode::from(2);
    }
    let printhor = printhor.canonicalize().unwrap_or(printhor);
    let firmware_dir = printhor.join("printhor");
    if system_toolchain && (sandbox_dir.is_some() || setup_only || show_usage || !clean.is_empty()) {
        eprintln!("--system-toolchain uses the tools in PATH: it goes without --sandbox, --setup, --usage and --clean\n{USAGE}");
        return ExitCode::from(2);
    }
    let sandbox = if system_toolchain {
        None
    } else {
        let Some(dir) = sandbox_dir.or_else(Sandbox::default_dir) else {
            eprintln!("no place for the sandbox (no home directory): pass --sandbox <dir>");
            return ExitCode::from(2);
        };
        match Sandbox::open(&dir) {
            Ok(sandbox) => Some(Arc::new(sandbox)),
            Err(e) => {
                eprintln!("cannot create the sandbox in {}: {e}", dir.display());
                return ExitCode::FAILURE;
            }
        }
    };
    if show_usage || !clean.is_empty() {
        let Some(sandbox) = sandbox else { unreachable!("--usage and --clean need the sandbox") };
        clean.sort();
        clean.dedup();
        for part in &clean {
            match sandbox.clean(part) {
                Ok(freed) => println!("emptied {part}: {} freed", human_size(freed)),
                Err(e) => {
                    eprintln!("{e} (is a helper still running?)");
                    return ExitCode::FAILURE;
                }
            }
        }
        print_usage(&sandbox.usage());
        return ExitCode::SUCCESS;
    }
    let c_compiler = tokio::task::spawn_blocking(system::detect).await.unwrap_or_default();
    let print_c_compiler = || {
        if c_compiler.found {
            println!("  C compiler {}", system::summary(&c_compiler));
        } else {
            println!();
            println!("  !! C compiler and linker missing: {}", system::summary(&c_compiler));
            println!();
            for line in wrap(&c_compiler.reason, 92) {
                println!("     {line}");
            }
            println!();
            println!("     How to install it:");
            for (i, step) in c_compiler.instructions.iter().enumerate() {
                for (j, line) in wrap(step, 88).iter().enumerate() {
                    println!("     {} {line}", if j == 0 { format!("{}.", i + 1) } else { "  ".into() });
                }
            }
            println!();
        }
    };
    let terminal: Log = Arc::new(|line: &str| println!("  {line}"));

    if setup_only {
        let Some(sandbox) = sandbox else { unreachable!("--setup needs the sandbox") };
        println!("Printhor Studio helper {}: setting up the sandbox {}", env!("CARGO_PKG_VERSION"), sandbox.root().display());
        print_c_compiler();
        let options = studio_extract::Options::for_checkout(&printhor);
        let targets: Vec<String> = match studio_extract::extract(&options) {
            Ok(catalog) => {
                let mut targets: Vec<String> = catalog.boards.iter().map(|b| b.target.clone()).collect();
                targets.sort();
                targets.dedup();
                targets
            }
            Err(e) => {
                eprintln!("cannot read the catalog of the checkout ({e}): installing no target");
                Vec::new()
            }
        };
        let failures = {
            let sandbox = sandbox.clone();
            tokio::task::spawn_blocking(move || sandbox.provision(&firmware_dir, &targets, &terminal)).await.unwrap_or_default()
        };
        return if failures.is_empty() && c_compiler.found {
            println!("The sandbox is ready.");
            ExitCode::SUCCESS
        } else {
            if !c_compiler.found {
                println!("The sandbox is set up, but builds need the C compiler (above).");
            }
            ExitCode::FAILURE
        };
    }
    let target_root = target_root.unwrap_or_else(|| match &sandbox {
        Some(sandbox) => sandbox.builds_for(&printhor),
        None => printhor.join("target").join("studio"),
    });
    let token_file = match &sandbox {
        Some(sandbox) => sandbox.token_file(),
        None => target_root.join("helper-token"),
    };
    let token = match token {
        Some(t) if is_valid_token(&t) => t,
        Some(_) => {
            eprintln!("--token: at least 16 letters, digits, `-` or `_`");
            return ExitCode::from(2);
        }
        None => match load_or_create_token(&token_file, new_token) {
            Ok(t) => t,
            Err(e) => {
                eprintln!("cannot write the token to {}: {e}", token_file.display());
                return ExitCode::FAILURE;
            }
        },
    };
    origins.sort();
    origins.dedup();

    let source = studio_extract::checkout_source(&printhor).unwrap_or_default();
    let config = Config {
        printhor_dir: printhor.clone(),
        target_root: target_root.clone(),
        token: token.clone(),
        port,
        allowed_origins: origins.clone(),
        cargo: sandbox.as_ref().map(|s| s.bin("cargo").into_os_string()).unwrap_or_else(|| OsString::from("cargo")),
        sandbox: sandbox.clone(),
        catalog: None,
        check_targets: true,
    };
    let state = AppState::new(config);
    let listener = match tokio::net::TcpListener::bind(("127.0.0.1", port)).await {
        Ok(l) => l,
        Err(e) => {
            eprintln!("cannot listen on 127.0.0.1:{port}: {e} (another helper running? try --port)");
            return ExitCode::FAILURE;
        }
    };

    println!("Printhor Studio helper {}", env!("CARGO_PKG_VERSION"));
    println!(
        "  checkout   {} (printhor {}{}{})",
        printhor.display(),
        source.version,
        source.git_rev.as_deref().map(|r| format!(" @ {}", &r[..r.len().min(10)])).unwrap_or_default(),
        if source.dirty { ", modified" } else { "" }
    );
    println!("  builds in  {}/<board>", target_root.display());
    match &sandbox {
        Some(sandbox) => println!(
            "  tools in   {} (sandbox; installed when the studio asks: a build, picotool)",
            sandbox.root().display()
        ),
        None => println!("  tools in   PATH (system toolchain)"),
    }
    print_c_compiler();
    println!("  listening  http://127.0.0.1:{port}");
    println!("  origins    {}", origins.join(", "));
    println!();
    println!("  token      {token}");
    println!();
    println!("Paste the token in the studio (Review & build → Local helper). Ctrl-C stops the helper.");

    let app = router(state.clone());
    let server = axum::serve(listener, app);
    tokio::select! {
        result = server => {
            if let Err(e) = result {
                eprintln!("server error: {e}");
                return ExitCode::FAILURE;
            }
        }
        _ = tokio::signal::ctrl_c() => {
            eprintln!("\nstopping (cancelling the running build, if any)");
            state.builds.shutdown().await;
        }
    }
    ExitCode::SUCCESS
}

/// Splits a paragraph into lines of at most `width` characters (at spaces)
fn wrap(text: &str, width: usize) -> Vec<String> {
    let mut lines = Vec::new();
    let mut line = String::new();
    for word in text.split_whitespace() {
        if !line.is_empty() && line.chars().count() + 1 + word.chars().count() > width {
            lines.push(std::mem::take(&mut line));
        }
        if !line.is_empty() {
            line.push(' ');
        }
        line.push_str(word);
    }
    if !line.is_empty() {
        lines.push(line);
    }
    lines
}

/// The disk space of the sandbox, part by part
fn print_usage(usage: &SandboxUsage) {
    println!("sandbox {}: {}", usage.dir, human_size(usage.total));
    for part in &usage.parts {
        let share = if usage.total > 0 { part.bytes as f64 * 100.0 / usage.total as f64 } else { 0.0 };
        println!("  {:<10} {:>9} {share:>5.1} %  {}", part.id, human_size(part.bytes), part.label);
    }
    println!("empty a part with --clean <{}|all>", SANDBOX_PARTS.join(","));
}
