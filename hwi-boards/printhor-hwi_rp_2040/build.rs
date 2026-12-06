//! Exports the path of the board memory layout to the firmware build script, which links it:
//! `DEP_PRINTHOR_HWI_RP_2040_MEMORY_X` (see `links` in Cargo.toml). This way it is found wherever this
//! crate is (the repository or the crates.io registry)
//!
//! * `rpi-pico/memory.x`: the Raspberry Pi Pico (`rp-2040`)
//! * `skr-pico/memory.x`: the BTT SKR Pico V1.0 (`skr_pico_v1`): the last 4 KB sector of the first
//!   2 MB of the flash is kept out of the image, for the settings (M500)

fn main() {
    let layout = match std::env::var_os("CARGO_FEATURE_SKR_PICO_V1") {
        Some(_) => "skr-pico",
        None => "rpi-pico",
    };
    let memory_x = std::path::PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").unwrap())
        .join(layout)
        .join("memory.x");
    println!("cargo::metadata=memory_x={}", memory_x.display());
    println!("cargo::rerun-if-changed=build.rs");
    // A single extruder (`NUM_EXTRUDERS`, see `printhor_hwa_common::NUM_EXTRUDERS`): a clear
    // message instead of the build errors of the code of the extra ones
    println!("cargo::rerun-if-env-changed=NUM_EXTRUDERS");
    let extruders = std::env::var("NUM_EXTRUDERS").ok().and_then(|v| v.trim().parse::<usize>().ok());
    if let Some(n) = extruders.filter(|n| *n > 1) {
        panic!("NUM_EXTRUDERS = {}: the Raspberry Pi Pico and the SKR Pico drive one extruder", n);
    }
}
