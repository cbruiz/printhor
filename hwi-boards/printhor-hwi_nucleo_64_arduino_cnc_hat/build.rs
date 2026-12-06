//! A single extruder (`NUM_EXTRUDERS`, see `printhor_hwa_common::NUM_EXTRUDERS`): a clear message
//! instead of the build errors of the code of the extra ones

fn main() {
    println!("cargo::rerun-if-changed=build.rs");
    println!("cargo::rerun-if-env-changed=NUM_EXTRUDERS");
    let extruders = std::env::var("NUM_EXTRUDERS").ok().and_then(|v| v.trim().parse::<usize>().ok());
    if let Some(n) = extruders.filter(|n| *n > 1) {
        panic!("NUM_EXTRUDERS = {}: the Nucleo-64 with the Arduino CNC Hat drives one extruder", n);
    }
}
