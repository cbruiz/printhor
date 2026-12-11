//! A board selected (not only the family) and a single extruder (`NUM_EXTRUDERS`, see
//! `printhor_hwa_common::NUM_EXTRUDERS`): a clear message instead of the build errors of the HAL
//! without a chip or of the code of the extra extruders

fn main() {
    // The family alone (`nucleo_64_arduino_cnc_hat` of the firmware) has no chip: said here, at the
    // start of the build, instead of the HAL failing far from it
    let has = |feature: &str| std::env::var_os(feature).is_some();
    if !has("CARGO_FEATURE_NUCLEO64_L476RG") && !has("CARGO_FEATURE_NUCLEO64_F410RB") {
        panic!(
            "Nucleo-64 + Arduino CNC Hat: select the board, `nucleo64-l476rg` or `nucleo64-f410rb`, alone or \
             with its usual options (the firmware profiles `nucleo64-l476rg_base` or `nucleo64-f410rb_base`)"
        );
    }
    println!("cargo::rerun-if-changed=build.rs");
    println!("cargo::rerun-if-env-changed=NUM_EXTRUDERS");
    let extruders = std::env::var("NUM_EXTRUDERS").ok().and_then(|v| v.trim().parse::<usize>().ok());
    if let Some(n) = extruders.filter(|n| *n > 1) {
        panic!("NUM_EXTRUDERS = {}: the Nucleo-64 with the Arduino CNC Hat drives one extruder", n);
    }
}
