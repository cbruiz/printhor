//! `studio-extract [--printhor <dir>] [--curated <dir>] [-o <file>] [--check]`
//!
//! Builds the Printhor Studio catalog from a printhor checkout and writes it as pretty JSON
//! (default: `catalog/catalog.json` of the studio). With `--check`, writes nothing and fails if the
//! stored catalog is stale (the git revision and the dirty flag aside) or if there are warnings.

use std::path::PathBuf;
use std::process::ExitCode;

use studio_extract::{Options, default_printhor_dir, extract, normalized_for_check, studio_catalog_dir};

const USAGE: &str = "usage: studio-extract [--printhor <dir>] [--curated <dir>] [-o|--output <file>] [--check]";

fn main() -> ExitCode {
    let mut printhor: Option<PathBuf> = None;
    let mut curated: Option<PathBuf> = None;
    let mut output: Option<PathBuf> = None;
    let mut check = false;
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--printhor" => printhor = args.next().map(PathBuf::from),
            "--curated" => curated = args.next().map(PathBuf::from),
            "-o" | "--output" => output = args.next().map(PathBuf::from),
            "--check" => check = true,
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
    let mut options = Options::for_checkout(&printhor);
    if let Some(curated) = curated {
        options.curated_dir = curated;
    }
    let output = output.unwrap_or_else(|| studio_catalog_dir().join("catalog.json"));

    let catalog = match extract(&options) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("error: {e}");
            return ExitCode::FAILURE;
        }
    };
    for warning in &catalog.warnings {
        eprintln!("warning: {warning}");
    }
    eprintln!(
        "{} boards, {} features, {} parameters, {} warnings (printhor {}{}{})",
        catalog.boards.len(),
        catalog.features.len(),
        catalog.params.len(),
        catalog.warnings.len(),
        catalog.source.version,
        catalog.source.git_rev.as_deref().map(|r| format!(" @ {}", &r[..r.len().min(10)])).unwrap_or_default(),
        if catalog.source.dirty { ", dirty" } else { "" },
    );

    if check {
        let stored = std::fs::read_to_string(&output)
            .ok()
            .and_then(|text| studio_core::Catalog::from_json(&text).ok());
        let up_to_date = stored.is_some_and(|s| normalized_for_check(&s) == normalized_for_check(&catalog));
        if !up_to_date {
            eprintln!("{} is stale: regenerate it with studio-extract", output.display());
        }
        return if up_to_date && catalog.warnings.is_empty() { ExitCode::SUCCESS } else { ExitCode::FAILURE };
    }

    let json = match catalog.to_json() {
        Ok(j) => j + "\n",
        Err(e) => {
            eprintln!("error: {e}");
            return ExitCode::FAILURE;
        }
    };
    if let Some(dir) = output.parent()
        && let Err(e) = std::fs::create_dir_all(dir)
    {
        eprintln!("error: {}: {e}", dir.display());
        return ExitCode::FAILURE;
    }
    if let Err(e) = std::fs::write(&output, json) {
        eprintln!("error: {}: {e}", output.display());
        return ExitCode::FAILURE;
    }
    eprintln!("wrote {}", output.display());
    ExitCode::SUCCESS
}
