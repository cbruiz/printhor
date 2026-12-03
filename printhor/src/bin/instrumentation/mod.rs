//! This module provides instrumentation utils for debugging and validation
pub(crate) mod data_points;
pub(crate) mod gcode;
pub(crate) mod machinery;
#[cfg(feature = "s-plot-bin")]
pub(crate) mod plot_layout;
