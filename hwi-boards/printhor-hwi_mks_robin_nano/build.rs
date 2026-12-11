//! Exports the path of the board memory layout (`mks_robin_nano_3_1/memory.x` or
//! `mks_robin_nano_1_2/memory.x`, by the board feature) to the firmware build script, which links it:
//! `DEP_PRINTHOR_HWI_MKS_ROBIN_NANO_MEMORY_X` (see `links` in Cargo.toml). This way it is found
//! wherever this crate is (the repository or the crates.io registry)

fn main() {
    // The family alone (`mks_robin_nano` of the firmware) has no chip: said here, at the start of
    // the build, instead of the HAL failing far from it
    let has = |feature: &str| std::env::var_os(feature).is_some();
    if !has("CARGO_FEATURE_MKS_ROBIN_NANO_V3_1") && !has("CARGO_FEATURE_MKS_ROBIN_NANO_V1_2") {
        panic!(
            "MKS Robin Nano: select the board, `mks_robin_nano_v3_1` or `mks_robin_nano_v1_2`, alone or with \
             its usual options (the firmware profiles `mks_robin_nano_base` or `mks_robin_nano_fdm` of the V3.1, \
             `mks_robin_nano_v1_2_base` or `mks_robin_nano_v1_2_fdm` of the V1.2)"
        );
    }
    let board_dir = if std::env::var_os("CARGO_FEATURE_MKS_ROBIN_NANO_V1_2").is_some() {
        "mks_robin_nano_1_2"
    } else {
        "mks_robin_nano_3_1"
    };
    let memory_x = std::path::PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").unwrap())
        .join(board_dir)
        .join("memory.x");
    println!("cargo::metadata=memory_x={}", memory_x.display());
    println!("cargo::rerun-if-changed=build.rs");
    multi_extruder_cfg();
}

/// `NUM_EXTRUDERS` (see `printhor_hwa_common::NUM_EXTRUDERS`): more than one extruder sets
/// `cfg(multi_extruder)`, so that the code of the second extruder is not even compiled with one
/// (the default). Cargo reruns this, and rebuilds the crate, when the variable changes
fn multi_extruder_cfg() {
    println!("cargo::rustc-check-cfg=cfg(multi_extruder)");
    println!("cargo::rerun-if-env-changed=NUM_EXTRUDERS");
    let extruders = std::env::var("NUM_EXTRUDERS").ok().and_then(|v| v.trim().parse::<usize>().ok());
    // The E sockets of the board: E0 and E1 on the V3.1 (the V1.2: not implemented yet)
    let max = if std::env::var_os("CARGO_FEATURE_MKS_ROBIN_NANO_V1_2").is_some() { 1 } else { 2 };
    if let Some(n) = extruders.filter(|n| *n > max) {
        panic!("NUM_EXTRUDERS = {}: the MKS Robin Nano drives {} extruder(s) at most", n, max);
    }
    if extruders.is_some_and(|n| n > 1) {
        println!("cargo::rustc-cfg=multi_extruder");
    }
}
