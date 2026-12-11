//! `studio-footprint [--printhor <dir>] [--catalog <file>] [-o <file>] [--profiles a,b] [--jobs N]
//!                   [--target-dir <dir>] [--fresh] [--resume] [--retry-failed] [--dry-run]`
//! `studio-footprint --check [--catalog <file>] [-o <file>] [--tolerance <percent>] <build.txt>...`
//!
//! Measures the flash and the static RAM of printhor builds, for the estimates of Printhor Studio
//! (`studio_core::footprint`). For every profile of the catalog it builds the jobs of
//! `footprint::plan`: the profile alone, plus each feature that can be added, the purpose and
//! kinematics combinations, and the sizing parameters at a second value. Each worker has a target
//! directory of its own (default `<checkout>/target/studio-footprint/w<N>`), so the user's target
//! directory is left alone, and builds of the same profile stay incremental.
//!
//! The results go to `catalog/footprint.json` (default) after every build. A second run on the same
//! sources skips what is there already (`--fresh` measures everything again, `--retry-failed` the
//! builds that failed: after a fix in printhor). The sources are told apart by a fingerprint of the
//! revision and the uncommitted changes of the checkout: on other sources everything is measured
//! again, since the measurements of different sources do not add up (a profile measured before a
//! change, its features after it). `--resume` keeps them anyway (a change that does not touch the
//! firmware).
//!
//! `--check` builds nothing: it compares the estimate of the studio with real builds, the ones of
//! `tools/cicd_build_firmware.sh` (their `.txt`, which records the sizes; for older ones, which do
//! not, an `.elf` next to it), and fails when the flash or the RAM estimated is off by more than the
//! tolerance (default 3 %).

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode};
use std::sync::{Arc, Mutex};
use std::time::Instant;

use studio_core::Catalog;
use studio_core::footprint::{self, Footprint, Job, Measurement, Size};
use studio_core::image::Firmware;
use studio_extract::{cargo, default_printhor_dir, studio_catalog_dir};

const USAGE: &str = "usage: studio-footprint [--printhor <dir>] [--catalog <file>] [-o <file>] [--profiles a,b] \
                     [--jobs N] [--target-dir <dir>] [--fresh] [--resume] [--retry-failed] [--dry-run]\n       \
                     studio-footprint --check [--catalog <file>] [-o <file>] [--tolerance <percent>] <build.txt>...";

struct State {
    footprint: Footprint,
    output: PathBuf,
    done: usize,
    total: usize,
}

fn main() -> ExitCode {
    let mut printhor: Option<PathBuf> = None;
    let mut catalog_path = studio_catalog_dir().join("catalog.json");
    let mut output = studio_catalog_dir().join("footprint.json");
    let mut profiles: Option<Vec<String>> = None;
    let mut workers = 3usize;
    let mut target_dir: Option<PathBuf> = None;
    let mut fresh = false;
    let mut resume = false;
    let mut check = false;
    let mut tolerance = 3.0f64;
    let mut builds: Vec<PathBuf> = Vec::new();
    let mut dry_run = false;
    let mut retry_failed = false;
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--printhor" => printhor = args.next().map(PathBuf::from),
            "--catalog" => catalog_path = args.next().map(PathBuf::from).unwrap_or(catalog_path),
            "-o" | "--output" => output = args.next().map(PathBuf::from).unwrap_or(output),
            "--profiles" => profiles = args.next().map(|s| s.split(',').map(str::to_string).collect()),
            "--jobs" => workers = args.next().and_then(|s| s.parse().ok()).unwrap_or(workers).max(1),
            "--target-dir" => target_dir = args.next().map(PathBuf::from),
            "--fresh" => fresh = true,
            "--resume" => resume = true,
            "--check" => check = true,
            "--tolerance" => tolerance = args.next().and_then(|s| s.parse().ok()).unwrap_or(tolerance),
            "--dry-run" => dry_run = true,
            "--retry-failed" => retry_failed = true,
            "-h" | "--help" => {
                println!("{USAGE}");
                return ExitCode::SUCCESS;
            }
            other if check && !other.starts_with('-') => builds.push(PathBuf::from(other)),
            other => {
                eprintln!("unexpected argument `{other}`\n{USAGE}");
                return ExitCode::from(2);
            }
        }
    }
    if check {
        return check_builds(&catalog_path, &output, &builds, tolerance);
    }
    let Some(printhor) = printhor.or_else(default_printhor_dir) else {
        eprintln!("no printhor checkout found: pass --printhor <dir>");
        return ExitCode::from(2);
    };
    let catalog = match std::fs::read_to_string(&catalog_path).map_err(|e| e.to_string()).and_then(|j| Catalog::from_json(&j).map_err(|e| e.to_string())) {
        Ok(c) => Arc::new(c),
        Err(e) => {
            eprintln!("cannot read the catalog {}: {e} (run studio-extract first)", catalog_path.display());
            return ExitCode::FAILURE;
        }
    };
    let target_dir = target_dir.unwrap_or_else(|| printhor.join("target").join("studio-footprint"));

    // What is measured already
    let mut existing = if fresh {
        Footprint::default()
    } else {
        std::fs::read_to_string(&output).ok().and_then(|j| Footprint::from_json(&j).ok()).unwrap_or_default()
    };
    let tree = tree_fingerprint(&printhor);
    if !fresh && !resume && !existing.measurements.is_empty() && (tree.is_none() || existing.tree != tree) {
        eprintln!(
            "the measurements are of other sources ({} now): measuring everything again (--resume keeps them)",
            tree.as_deref().unwrap_or("unknown")
        );
        existing = Footprint::default();
    }
    existing.tree = tree;
    existing.source = catalog.source.clone();
    existing.cargo_profile = studio_core::spec::CargoProfile::default().name().to_string();
    // Measurements the plan no longer has (for the profiles measured now) are dropped
    let planned: std::collections::BTreeSet<String> = match &profiles {
        Some(list) => list.iter().flat_map(|p| footprint::plan(&catalog, p)).map(|j| j.measurement.key()).collect(),
        None => catalog
            .boards
            .iter()
            .flat_map(|b| b.profiles.iter())
            .flat_map(|p| footprint::plan(&catalog, &p.id))
            .map(|j| j.measurement.key())
            .collect(),
    };
    let before = existing.measurements.len();
    existing.measurements.retain(|m| {
        planned.contains(&m.key()) || profiles.as_ref().is_some_and(|list| !list.contains(&m.profile))
    });
    if existing.measurements.len() != before {
        eprintln!("dropped {} measurement(s) no longer planned", before - existing.measurements.len());
    }
    if retry_failed {
        let before = existing.measurements.len();
        existing.measurements.retain(|m| m.error.is_none() || profiles.as_ref().is_some_and(|list| !list.contains(&m.profile)));
        eprintln!("{} failed build(s) to measure again", before - existing.measurements.len());
    }
    let known: std::collections::BTreeSet<String> = existing.measurements.iter().map(|m| m.key()).collect();

    // The jobs, grouped by profile (a worker keeps the builds of a profile incremental)
    let wanted: Vec<String> = match &profiles {
        Some(list) => list.clone(),
        None => catalog.boards.iter().flat_map(|b| b.profiles.iter().map(|p| p.id.clone())).collect(),
    };
    let mut by_profile: Vec<(String, Vec<Job>)> = wanted
        .iter()
        .map(|p| (p.clone(), footprint::plan(&catalog, p).into_iter().filter(|j| !known.contains(&j.measurement.key())).collect::<Vec<_>>()))
        .filter(|(_, jobs)| !jobs.is_empty())
        .collect();
    by_profile.sort_by_key(|(_, jobs)| std::cmp::Reverse(jobs.len()));
    let total: usize = by_profile.iter().map(|(_, j)| j.len()).sum();
    for (profile, jobs) in &by_profile {
        eprintln!("{profile}: {} build(s)", jobs.len());
    }
    eprintln!("{total} build(s) to measure with {workers} worker(s), target directories under {}", target_dir.display());
    if dry_run || total == 0 {
        return ExitCode::SUCCESS;
    }

    // Spread the profiles over the workers (the biggest first, to the least loaded)
    let mut queues: Vec<Vec<Job>> = vec![Vec::new(); workers];
    for (_, jobs) in by_profile {
        let lightest = (0..workers).min_by_key(|i| queues[*i].len()).unwrap_or(0);
        queues[lightest].extend(jobs);
    }
    let state = Arc::new(Mutex::new(State { footprint: existing, output, done: 0, total }));
    let started = Instant::now();
    let handles: Vec<_> = queues
        .into_iter()
        .enumerate()
        .filter(|(_, q)| !q.is_empty())
        .map(|(i, queue)| {
            let (catalog, state, printhor) = (catalog.clone(), state.clone(), printhor.clone());
            let dir = target_dir.join(format!("w{i}"));
            std::thread::spawn(move || {
                for job in queue {
                    let t = Instant::now();
                    let measurement = measure(&catalog, &printhor, &dir, &job);
                    let mut s = state.lock().expect("state");
                    s.done += 1;
                    let what = describe(&measurement);
                    eprintln!("[{}/{}] w{i} {} ({:.1} s)", s.done, s.total, what, t.elapsed().as_secs_f64());
                    let key = measurement.key();
                    s.footprint.measurements.retain(|m| m.key() != key);
                    s.footprint.measurements.push(measurement);
                    sort(&mut s.footprint.measurements);
                    if let Err(e) = write_atomic(&s.output, &s.footprint.to_json()) {
                        eprintln!("cannot write {}: {e}", s.output.display());
                    }
                }
            })
        })
        .collect();
    for h in handles {
        let _ = h.join();
    }
    let s = state.lock().expect("state");
    let failed = s.footprint.measurements.iter().filter(|m| m.error.is_some()).count();
    eprintln!(
        "done in {:.0} s: {} measurement(s), {failed} failed build(s), written to {}",
        started.elapsed().as_secs_f64(),
        s.footprint.measurements.len(),
        s.output.display()
    );
    ExitCode::SUCCESS
}

/// Compares the estimates with real builds (see the module documentation)
fn check_builds(catalog_path: &Path, footprint_path: &Path, builds: &[PathBuf], tolerance: f64) -> ExitCode {
    use studio_core::{footprint::estimate, prebuilt};
    let read = |path: &Path| std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()));
    let (catalog, footprint) = match (
        read(catalog_path).and_then(|j| Catalog::from_json(&j).map_err(|e| e.to_string())),
        read(footprint_path).and_then(|j| Footprint::from_json(&j).map_err(|e| e.to_string())),
    ) {
        (Ok(c), Ok(f)) => (c, f),
        (Err(e), _) | (_, Err(e)) => {
            eprintln!("{e}");
            return ExitCode::FAILURE;
        }
    };
    if builds.is_empty() {
        eprintln!("no build to check: pass the .txt of the builds of tools/cicd_build_firmware.sh");
        return ExitCode::from(2);
    }
    let pct = |estimated: u64, real: u32| (estimated as f64 - real as f64) / f64::from(real.max(1)) * 100.0;
    let mut failed = false;
    println!("{:<44} {:>9} {:>9} {:>7}   {:>7} {:>7} {:>7}", "build", "flash", "estimate", "error", "RAM", "estim.", "error");
    for txt in builds {
        let result = (|| -> Result<(String, Size, u64, u64), String> {
            let info = prebuilt::parse_info(&read(txt)?).map_err(|e| e.to_string())?;
            let imported = prebuilt::spec_from_info(&catalog, &info).map_err(|e| e.to_string())?;
            let r = imported.spec.resolve(&catalog).map_err(|e| e.to_string())?;
            let e = estimate(&footprint, &r).ok_or("no measurements of its board")?;
            // The sizes the build recorded in its .txt; for the .txt of older builds, which lack
            // them, the ELF next to it (tools/cicd_build_firmware.sh publishes no ELF)
            let real = match (info.size, info.static_ram) {
                (Some(flash), Some(ram)) => Size { flash, ram, code: info.code },
                _ => {
                    let elf = txt.with_extension("elf");
                    let fw = Firmware::from_elf(&std::fs::read(&elf).map_err(|e| format!("{}: {e}", elf.display()))?)
                        .map_err(|e| e.to_string())?;
                    let report = fw.size_report(&r.board.memory);
                    Size { flash: report.flash_bytes, ram: report.ram_bytes, code: report.code_bytes }
                }
            };
            let name = txt.file_stem().map(|s| s.to_string_lossy().to_string()).unwrap_or_default();
            Ok((name, real, e.flash, e.ram))
        })();
        match result {
            Ok((name, real, flash, ram)) => {
                let (ef, er) = (pct(flash, real.flash), pct(ram, real.ram));
                let off = ef.abs() > tolerance || er.abs() > tolerance;
                failed |= off;
                println!(
                    "{name:<44} {:>9} {:>9} {:>+6.1}%   {:>7} {:>7} {:>+6.1}%{}",
                    real.flash,
                    flash,
                    ef,
                    real.ram,
                    ram,
                    er,
                    if off { "  <- off" } else { "" }
                );
            }
            Err(e) => {
                failed = true;
                println!("{:<44} cannot be estimated: {e}", txt.display());
            }
        }
    }
    if failed {
        eprintln!("some estimates are off by more than {tolerance} %");
        ExitCode::FAILURE
    } else {
        ExitCode::SUCCESS
    }
}

/// The revision of the checkout and a hash of its uncommitted changes (the studio itself left out:
/// it is not in the firmware), `None` out of git
fn tree_fingerprint(checkout: &Path) -> Option<String> {
    let git = |args: &[&str]| -> Option<Vec<u8>> {
        let out = Command::new("git").current_dir(checkout).args(args).output().ok()?;
        out.status.success().then_some(out.stdout)
    };
    let rev = String::from_utf8(git(&["rev-parse", "HEAD"])?).ok()?.trim().to_string();
    let exclude = ":(exclude)printhor-studio";
    let mut changes = git(&["diff", "HEAD", "--", ".", exclude])?;
    // The untracked files of the sources, with their content
    let untracked = git(&["ls-files", "--others", "--exclude-standard", "--", ".", exclude])?;
    for file in String::from_utf8_lossy(&untracked).lines() {
        changes.extend_from_slice(file.as_bytes());
        changes.extend(std::fs::read(checkout.join(file)).unwrap_or_default());
    }
    if changes.is_empty() {
        return Some(rev);
    }
    // FNV-1a
    let hash = changes.iter().fold(0xcbf2_9ce4_8422_2325u64, |h, b| (h ^ u64::from(*b)).wrapping_mul(0x0100_0000_01b3));
    Some(format!("{rev}+{hash:016x}"))
}

fn describe(m: &Measurement) -> String {
    let mut what = m.profile.clone();
    for f in &m.features {
        what.push_str(&format!(" +{f}"));
    }
    for (k, v) in &m.overrides {
        what.push_str(&format!(" {k}={v}"));
    }
    match (&m.size, &m.error) {
        (Some(s), _) => format!("{what}: flash {} B, RAM {} B", s.flash, s.ram),
        (_, Some(e)) => format!("{what}: FAILED {e}"),
        _ => what,
    }
}

fn sort(measurements: &mut [Measurement]) {
    measurements.sort_by(|a, b| {
        (a.profile.as_str(), a.overrides.len(), a.features.len(), &a.features, a.key()).cmp(&(
            b.profile.as_str(),
            b.overrides.len(),
            b.features.len(),
            &b.features,
            b.key(),
        ))
    });
}

fn write_atomic(path: &Path, text: &str) -> std::io::Result<()> {
    let tmp = path.with_extension("json.tmp");
    std::fs::write(&tmp, text)?;
    std::fs::rename(tmp, path)
}

/// Builds one job and reads the size of its ELF
fn measure(catalog: &Catalog, printhor: &Path, target_dir: &Path, job: &Job) -> Measurement {
    let mut m = job.measurement.clone();
    let fail = |mut m: Measurement, error: String| {
        m.error = Some(error);
        m
    };
    let Some(spec) = m.spec(catalog) else { return fail(m, "unknown profile".into()) };
    let r = match spec.resolve(catalog) {
        Ok(r) => r,
        Err(e) => return fail(m, e.to_string()),
    };
    let env: BTreeMap<String, String> = match r.env() {
        Ok(env) => env,
        Err(e) => return fail(m, e.to_string()),
    };
    let mut command = Command::new("cargo");
    command.current_dir(printhor.join("printhor")).args(r.cargo_args()).args(["--color", "never"]);
    for var in cargo::inherited_vars() {
        command.env_remove(var);
    }
    command.env("CARGO_TARGET_DIR", target_dir).envs(&env);
    let output = match command.output() {
        Ok(o) => o,
        Err(e) => return fail(m, format!("cannot run cargo: {e}")),
    };
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        let reason = cargo::failure_summary(&stderr).unwrap_or_else(|| format!("cargo exited with {}", output.status));
        return fail(m, reason);
    }
    let elf = target_dir.join(&r.board.target).join(r.spec.cargo_profile.dir()).join("printhor");
    let bytes = match std::fs::read(&elf) {
        Ok(b) => b,
        Err(e) => return fail(m, format!("cannot read {}: {e}", elf.display())),
    };
    match Firmware::from_elf(&bytes) {
        Ok(fw) => {
            let report = fw.size_report(&r.board.memory);
            m.size = Some(Size { flash: report.flash_bytes, ram: report.ram_bytes, code: report.code_bytes });
            m
        }
        Err(e) => fail(m, format!("not a firmware: {e}")),
    }
}
