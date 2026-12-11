//! Exports the path of the board memory layout (`skr_mini_e3_v3/memory.x`) to the firmware build script,
//! which links it: `DEP_PRINTHOR_HWI_SKR_MINI_E3_MEMORY_X` (see `links` in Cargo.toml). This way it is found wherever this
//! crate is (the repository or the crates.io registry). The same for the placement of the hot code in RAM
//! (`skr_mini_e3_v3/ram_code.x`, firmware feature `motion-in-ram`): `DEP_PRINTHOR_HWI_SKR_MINI_E3_RAM_CODE_X`

fn main() {
    // The family alone (`skr_mini_e3` of the firmware) has no chip: said here, at the start of the
    // build, instead of the HAL failing far from it
    if std::env::var_os("CARGO_FEATURE_SKR_MINI_E3_V3").is_none() {
        panic!(
            "SKR Mini E3: select the board, `skr_mini_e3_v3`, alone or with its usual options (the \
             firmware profile `skr_mini_e3_v3_base`)"
        );
    }
    let dir = std::path::PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").unwrap()).join("skr_mini_e3_v3");
    let memory_x = dir.join("memory.x");
    println!("cargo::metadata=memory_x={}", memory_x.display());
    println!("cargo::metadata=ram_code_x={}", dir.join("ram_code.x").display());
    println!("cargo::rerun-if-changed=build.rs");
    // A single extruder (`NUM_EXTRUDERS`, see `printhor_hwa_common::NUM_EXTRUDERS`): a clear
    // message instead of the build errors of the code of the extra ones
    println!("cargo::rerun-if-env-changed=NUM_EXTRUDERS");
    let extruders = std::env::var("NUM_EXTRUDERS").ok().and_then(|v| v.trim().parse::<usize>().ok());
    if let Some(n) = extruders.filter(|n| *n > 1) {
        panic!("NUM_EXTRUDERS = {}: the SKR Mini E3 V3 drives one extruder", n);
    }
}
