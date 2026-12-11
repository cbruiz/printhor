//! `NUM_EXTRUDERS` (see `printhor_hwa_common::NUM_EXTRUDERS`): more than one extruder sets
//! `cfg(multi_extruder)`, so that the code of the extra extruders is not even compiled with one
//! (the default). Cargo reruns this, and rebuilds the crate, when the variable changes (also when
//! it comes from `[env]` of `.cargo/config.toml`)

fn main() {
    println!("cargo::rustc-check-cfg=cfg(multi_extruder)");
    println!("cargo::rerun-if-env-changed=NUM_EXTRUDERS");
    println!("cargo::rerun-if-changed=build.rs");
    let extruders = std::env::var("NUM_EXTRUDERS").ok().and_then(|v| v.trim().parse::<usize>().ok());
    // The simulator drives four extruders at most (see `simulation::MAX_EXTRUDERS`)
    if let Some(n) = extruders.filter(|n| *n > 4) {
        panic!("NUM_EXTRUDERS = {}: the native simulator drives 4 extruders at most", n);
    }
    if extruders.is_some_and(|n| n > 1) {
        println!("cargo::rustc-cfg=multi_extruder");
    }
}
