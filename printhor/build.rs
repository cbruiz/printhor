#[allow(unused)]
use std::io::Write;

/// A linker script of a board crate (its memory layout `memory.x`, its `ram_code.x`): its build
/// script exports the path (`links` metadata), so it is found wherever the board crate is (this
/// repository or the crates.io registry)
#[allow(unused)]
fn board_memory_x(dep_env: &str) -> std::path::PathBuf {
    std::path::PathBuf::from(
        std::env::var_os(dep_env)
            .unwrap_or_else(|| panic!("{} is not set: the board crate does not export that linker script", dep_env)),
    )
}

/// `NUM_EXTRUDERS` (see `printhor_hwa_common::NUM_EXTRUDERS`): more than one extruder sets
/// `cfg(multi_extruder)`, so that the code of the extra extruders is not even compiled with one
/// (the default). Cargo reruns this, and rebuilds the crate, when the variable changes (also when
/// it comes from `[env]` of `.cargo/config.toml`)
fn multi_extruder_cfg() {
    println!("cargo::rustc-check-cfg=cfg(multi_extruder)");
    println!("cargo::rerun-if-env-changed=NUM_EXTRUDERS");
    println!("cargo::rerun-if-changed=build.rs");
    let extruders = std::env::var("NUM_EXTRUDERS").ok().and_then(|v| v.trim().parse::<usize>().ok());
    if extruders.is_some_and(|n| n > 1) {
        println!("cargo::rustc-cfg=multi_extruder");
    }
}

/// `cfg(laser_spindle_tool)`: an FDM machine (`with-e-axis`) with a laser or a spindle
/// (`with-laser-or-spindle`), a second kind of tool with an offset from the nozzle. It is the tool
/// after the extruders (`T<NUM_EXTRUDERS>`): once selected, the G-code positions are those of its
/// tip (see `MotionConfig::set_tool_offset`)
fn laser_spindle_tool_cfg() {
    println!("cargo::rustc-check-cfg=cfg(laser_spindle_tool)");
    let has = |feature: &str| std::env::var_os(format!("CARGO_FEATURE_{feature}")).is_some();
    if has("WITH_E_AXIS") && has("WITH_LASER_OR_SPINDLE") {
        println!("cargo::rustc-cfg=laser_spindle_tool");
    }
}

/// The step engine of the board (`step-engine-dma`): `cfg(step_streams)`, a stream of step times
/// per motor on timers that run free (the SKR Mini E3 V3: its DMA can not write the GPIO ports);
/// `cfg(step_train)`, a ring of periods played by a timer and DMA streams to the ports (the MKS
/// Robin Nano V3.1)
fn step_engine_cfg() {
    println!("cargo::rustc-check-cfg=cfg(step_streams)");
    println!("cargo::rustc-check-cfg=cfg(step_train)");
    let has = |feature: &str| std::env::var_os(format!("CARGO_FEATURE_{feature}")).is_some();
    if has("STEP_ENGINE_DMA") {
        match has("SKR_MINI_E3") {
            true => println!("cargo::rustc-cfg=step_streams"),
            false => println!("cargo::rustc-cfg=step_train"),
        }
    }
}

fn main() {
    multi_extruder_cfg();
    laser_spindle_tool_cfg();
    step_engine_cfg();
    // The class diagram of the documentation (design/architecture.md), where the rustdoc output
    // expects it (`target/doc/img`). In the repository checkout only: built from the crates.io
    // registry, `..` is the registry itself (and docs.rs does not document binary crates)
    let manifest_dir = std::path::PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let workspace_dir = manifest_dir.join("..");
    if workspace_dir.join("printhor-hwa-common").join("Cargo.toml").is_file() {
        let doc_in = manifest_dir.join("img").join("contract-class-diagram.png");
        let out = workspace_dir.join("target").join("doc").join("img");
        std::fs::create_dir_all(&out).unwrap();
        std::fs::copy(doc_in, out.join("contract-class-diagram.png")).unwrap();
    }

    cfg_if::cfg_if! {
        if #[cfg(feature="native")] {

        }
        else if #[cfg(feature="nucleo64-f410rb")] {
            println!("cargo:rustc-link-arg-bins=--nmagic");
            println!("cargo:rustc-link-arg-bins=-Tlink.x");
        }
        else if #[cfg(feature="nucleo64-l476rg")] {
            println!("cargo:rustc-link-arg-bins=--nmagic");
            println!("cargo:rustc-link-arg-bins=-Tlink.x");
        }
        else if #[cfg(any(feature="rp-2040", feature="skr_pico_v1"))] {
            let out = &std::path::PathBuf::from(std::env::var_os("OUT_DIR").unwrap());
            let memory_x_path = board_memory_x("DEP_PRINTHOR_HWI_RP_2040_MEMORY_X");
            let memory_x_path_str = memory_x_path.as_path().to_str().unwrap();
            std::fs::File::create(out.join("memory.x"))
                .unwrap()
                .write_all(std::fs::read(memory_x_path_str).unwrap().as_slice())
                .unwrap();
            println!("cargo:rustc-link-search={}", out.display());
            println!("cargo:rerun-if-changed={}", memory_x_path_str);

            println!("cargo:rustc-link-arg-bins=--nmagic");
            println!("cargo:rustc-link-arg-bins=-Tlink.x");
            println!("cargo:rustc-link-arg-bins=-Tlink-rp.x");
        }
        else if #[cfg(feature="mks_robin_nano")] {
            cfg_if::cfg_if! {
                if #[cfg(feature="without-bootloader")] {
                }
                else {
                    let out = &std::path::PathBuf::from(std::env::var_os("OUT_DIR").unwrap());
                    let memory_x_path = board_memory_x("DEP_PRINTHOR_HWI_MKS_ROBIN_NANO_MEMORY_X");
                    let memory_x_path_str = memory_x_path.as_path().to_str().unwrap();
                    std::fs::File::create(out.join("memory.x"))
                        .unwrap()
                        .write_all(std::fs::read(memory_x_path_str).unwrap().as_slice())
                        .unwrap();
                    println!("cargo:rustc-link-search={}", out.display());
                    println!("cargo:rerun-if-changed={}", memory_x_path_str);
                }
            }

            println!("cargo:rustc-link-arg-bins=--nmagic");
            println!("cargo:rustc-link-arg-bins=-Tlink.x");
        }
        else if #[cfg(feature="skr_mini_e3_v3")] {
            cfg_if::cfg_if! {
                if #[cfg(feature="without-bootloader")] {
                }
                else {
                    let out = &std::path::PathBuf::from(std::env::var_os("OUT_DIR").unwrap());
                    let memory_x_path = board_memory_x("DEP_PRINTHOR_HWI_SKR_MINI_E3_MEMORY_X");
                    let memory_x_path_str = memory_x_path.as_path().to_str().unwrap();
                    let mut memory_x = std::fs::File::create(out.join("memory.x")).unwrap();
                    memory_x.write_all(std::fs::read(memory_x_path_str).unwrap().as_slice()).unwrap();
                    println!("cargo:rustc-link-search={}", out.display());
                    println!("cargo:rerun-if-changed={}", memory_x_path_str);
                    // The hot paths of the motion in RAM (`motion-in-ram`): the board's
                    // `ram_code.x`, appended to memory.x. Not a script of its own after link.x:
                    // the linker hands each input section to the first rule of the scripts that
                    // matches it, and the `.text` of link.x would take them first. memory.x is
                    // included at the top of link.x
                    #[cfg(feature = "motion-in-ram")]
                    {
                        let ram_code_x = board_memory_x("DEP_PRINTHOR_HWI_SKR_MINI_E3_RAM_CODE_X");
                        memory_x.write_all(b"\n").unwrap();
                        memory_x.write_all(std::fs::read(&ram_code_x).unwrap().as_slice()).unwrap();
                        println!("cargo:rerun-if-changed={}", ram_code_x.display());
                    }
                }
            }
            println!("cargo:rustc-link-arg-bins=--nmagic");
            println!("cargo:rustc-link-arg-bins=-Tlink.x");
        }
        else {
            //compile_error!("No board set");
        }
    }

    #[cfg(feature = "with-defmt")]
    println!("cargo:rustc-link-arg-bins=-Tdefmt.x");

    // Identical code folding (rust-lld) on the boards: the functions whose machine code is the
    // same (e.g. `__aeabi_memcpy4`/`8`, empty functions, generic instances compiled to the same
    // code) share a single copy. ~1 KB of flash on the SKR Mini E3, the executed code is unchanged.
    // `all` and not `safe`: rustc emits no address-significance tables, so `safe` folds nothing.
    // Rust does not guarantee distinct addresses for distinct functions anyway (it merges them
    // itself). Not in unoptimized builds: a debugger would show a folded function by another name.
    let target_arch = std::env::var("CARGO_CFG_TARGET_ARCH").unwrap_or_default();
    let target_os = std::env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    let opt_level = std::env::var("OPT_LEVEL").unwrap_or_default();
    if target_arch == "arm" && target_os == "none" && opt_level != "0" {
        println!("cargo:rustc-link-arg-bins=--icf=all");
    }
}
