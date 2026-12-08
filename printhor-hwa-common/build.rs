//! `NUM_EXTRUDERS` (see [NUM_EXTRUDERS](src/lib.rs)): more than one extruder sets
//! `cfg(multi_extruder)`, so that the code of the extra extruders is not even compiled with one
//! (the default). Cargo reruns this, and rebuilds the crate, when the variable changes (also when
//! it comes from `[env]` of `.cargo/config.toml`)
//!
//! `cfg(real_backend = "...")`: the math backend in use (`f32`, also with Qfplib-M0, `f64`, `i64`
//! or `fp128`), by the
//! precedence of `math/mod.rs` (several `*-impl` features can be enabled at once: cargo unifies
//! them), and `cfg(real_float)` when it is a float one. For the tests of the backends

fn main() {
    println!("cargo::rustc-check-cfg=cfg(multi_extruder)");
    println!("cargo::rustc-check-cfg=cfg(real_float)");
    println!("cargo::rustc-check-cfg=cfg(real_backend, values(\"f32\", \"f64\", \"i64\", \"fp128\"))");
    let feature = |name: &str| std::env::var_os(format!("CARGO_FEATURE_{name}")).is_some();
    let backend = if feature("FIXED_POINT_128_IMPL") {
        Some("fp128")
    } else if feature("FLOAT_POINT_F64_IMPL") {
        Some("f64")
    } else if feature("FIXED_POINT_I64_IMPL") {
        Some("i64")
    } else if feature("FLOAT_POINT_F32_QFPLIB_IMPL") || feature("FLOAT_POINT_F32_IMPL") {
        // Qfplib-M0's: the f32 backend with other float routines on the MCU (the compiler's on
        // the host, where the tests run)
        Some("f32")
    } else {
        None
    };
    if let Some(backend) = backend {
        println!("cargo::rustc-cfg=real_backend=\"{backend}\"");
        if backend.starts_with('f') && backend != "fp128" {
            println!("cargo::rustc-cfg=real_float");
        }
    }
    println!("cargo::rerun-if-env-changed=NUM_EXTRUDERS");
    println!("cargo::rerun-if-changed=build.rs");
    let extruders = std::env::var("NUM_EXTRUDERS").ok().and_then(|v| v.trim().parse::<usize>().ok());
    // The extra extruders are E motors: a clear message instead of the build errors of their code
    if let Some(n) = extruders.filter(|n| *n > 1)
        && std::env::var_os("CARGO_FEATURE_WITH_E_AXIS").is_none()
    {
        panic!("NUM_EXTRUDERS = {}: more than one extruder needs the E axis (`with-e-axis`)", n);
    }
    if extruders.is_some_and(|n| n > 1) {
        println!("cargo::rustc-cfg=multi_extruder");
    }
}
