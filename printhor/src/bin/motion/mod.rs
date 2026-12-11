//! The Motion profile trait and its implementations
//!
mod micro_segment_interpolation;
#[cfg(feature = "with-motion-chaining")]
mod motion_chaining;
mod motion_profile_hybrid;
mod motion_profile_traits;
/// The position of the motors, exact (whole steps since an anchor)
mod motor_position;
/// Input shaping (feature `with-input-shaping`, `M593`)
#[cfg(feature = "with-input-shaping")]
mod input_shaping;
/// Pressure advance (feature `with-pressure-advance`, `M900`)
#[cfg(feature = "with-pressure-advance")]
mod pressure_advance;
mod segment_sampling;
/// On-target benchmarks (M801)
#[cfg(feature = "mcu-bench")]
pub mod mcu_bench;
#[cfg(all(test, feature = "perf-bench"))]
mod perf_bench;
#[cfg(all(test, feature = "op-count"))]
mod op_cost;
/// Step timing regularity of the executed step train (host)
#[cfg(test)]
mod step_timing_tests;
/// FDM extrusion along ironing and bridging sequences, planned and executed (see the module doc).
/// Cartesian and Core-XY: `F` is the speed of the head along its path in both
#[cfg(all(
    test,
    feature = "native",
    any(feature = "with-motion-cartessian-kinematics", feature = "with-motion-core-xy-kinematics"),
    not(any(feature = "with-motion-anthropomorphic-kinematics", feature = "with-motion-delta-kinematics")),
    feature = "with-e-axis",
    feature = "with-fan-layer"
))]
mod extrusion_tests;
// Re-exports

pub use micro_segment_interpolation::*;
#[cfg(feature = "with-motion-chaining")]
pub use motion_chaining::*;
#[cfg(test)]
pub use motion_chaining::counters as motion_chaining_counters;
pub use motion_profile_hybrid::*;
pub use motion_profile_traits::*;
pub use motor_position::*;
#[cfg(feature = "with-input-shaping")]
pub use input_shaping::*;
#[cfg(feature = "with-pressure-advance")]
pub use pressure_advance::*;
pub use segment_sampling::*;

#[cfg(all(feature = "with-pressure-advance", not(feature = "with-e-axis")))]
compile_error!("feature `with-pressure-advance` requires `with-e-axis`");

// `motion-in-ram`: the board's linker script places the functions of this module in RAM by their
// path (`ram_code.x` of the SKR Mini E3). Its entry points called from elsewhere (the planner, the
// stepper task) carry `#[cfg_attr(feature = "motion-in-ram", inline(never))]`: inlined into their
// callers, their code would stay in the flash with them
#[cfg(all(feature = "motion-in-ram", not(feature = "skr_mini_e3_v3")))]
compile_error!(
    "feature `motion-in-ram`: only the SKR Mini E3 V3 places the motion in RAM (its linker script \
     ram_code.x). The step interrupt alone: `step-isr-in-ram`"
);

#[cfg(test)]
mod motion_test {

    #[test]
    fn discrete_positioning_case_1() {}

    #[test]
    fn discrete_positioning_case_2() {}

    #[test]
    fn discrete_positioning_case_3() {}
}
