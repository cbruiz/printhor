//! The parameter panels of the UI: which parameters go together and in which order, following
//! the machine (geometry, end-stops, offsets, steps, dynamics, timing, drivers, heaters, tools,
//! communication, system).
//!
//! A panel has an optional **matrix** (one row per parameter, one column per axis, or per heater /
//! port) and a list of **scalars** (label · input · unit). In an axis matrix the columns are always
//! X, Y, Z, E and then the other axes, so a given axis always sits in the same column. Parameters
//! no panel lists end up in the last panel ("Other"), so a new catalog never hides anything.

/// The columns of a matrix
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Columns {
    /// One column per axis of the build: X, Y, Z, E, then A, B, C, I, J, K, U, V, W
    Axes,
    /// Fixed columns: (key, title)
    Fixed(&'static [(&'static str, &'static str)]),
}

/// A row of a matrix
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Row {
    /// A vector parameter: one input per axis (only in an axis matrix)
    Vector(&'static str),
    /// Scalar parameters, one per column: (column key, parameter)
    Cells {
        label: &'static str,
        cells: &'static [(&'static str, &'static str)],
        /// For booleans: the words for false and true (e.g. "min" / "max"), shown as a switch
        choices: Option<(&'static str, &'static str)>,
        /// Fixed text in the columns without a parameter (e.g. Z: "min")
        notes: &'static [(&'static str, &'static str)],
    },
    /// Read-only figure computed from other rows (see [Derived])
    Derived(Derived),
}

/// Figures computed from the parameters, shown in a matrix
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Derived {
    /// Steps per mm = full steps per mm × micro-steps
    StepsPerMm,
    /// The resolution: how far one step moves the axis, 1 / steps per mm
    MmPerStep,
    /// Top speed the step clock allows = step clock / steps per mm
    StepRateSpeed,
}

impl Derived {
    pub fn label(&self) -> String {
        match self {
            Derived::StepsPerMm => crate::t!("Steps per mm"),
            Derived::MmPerStep => crate::t!("Resolution (mm per step)"),
            Derived::StepRateSpeed => crate::t!("Top speed of the step clock"),
        }
    }

    pub fn unit(&self) -> &'static str {
        match self {
            Derived::StepsPerMm => "steps/mm",
            Derived::MmPerStep => "mm/step",
            Derived::StepRateSpeed => "mm/s",
        }
    }

    /// The text of a value: a whole number without decimals, else one; the resolution with at
    /// least 6 decimals, more to keep 4 significant digits of a fine one (up to 10)
    pub fn format(&self, value: f64) -> String {
        match self {
            Derived::MmPerStep => {
                let magnitude = if value > 0.0 { value.log10().floor() } else { 0.0 };
                let decimals = (3.0 - magnitude).clamp(6.0, 10.0) as usize;
                format!("{value:.decimals$}")
            }
            _ if value.fract().abs() < 1e-9 => format!("{value:.0}"),
            _ => format!("{value:.1}"),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Panel {
    /// Route segment and element id
    pub id: &'static str,
    pub title: &'static str,
    pub intro: &'static str,
    pub columns: Columns,
    pub rows: &'static [Row],
    pub scalars: &'static [&'static str],
}

impl Panel {
    /// Every parameter the panel lists
    pub fn params(&self) -> impl Iterator<Item = &'static str> + '_ {
        self.rows
            .iter()
            .flat_map(|row| -> Box<dyn Iterator<Item = &'static str>> {
                match row {
                    Row::Vector(name) => Box::new(std::iter::once(*name)),
                    Row::Cells { cells, .. } => Box::new(cells.iter().map(|(_, p)| *p)),
                    Row::Derived(_) => Box::new(std::iter::empty()),
                }
            })
            .chain(self.scalars.iter().copied())
    }

    pub fn contains(&self, param: &str) -> bool {
        self.params().any(|p| p == param)
    }
}

/// The axes in the order of the matrix columns
pub const AXIS_COLUMNS: [&str; 13] = ["x", "y", "z", "e", "a", "b", "c", "i", "j", "k", "u", "v", "w"];

const MIN_MAX: Option<(&str, &str)> = Some((crate::n!("min"), crate::n!("max")));
const SIGNAL: Option<(&str, &str)> = Some((crate::n!("normal"), crate::n!("inverted")));
const DIRECTION: Option<(&str, &str)> = Some((crate::n!("normal"), crate::n!("inverted")));
/// The heaters: the hot-end of each extruder (T1... with more than one), the bed and the chamber
const HEATERS: &[(&str, &str)] = &[
    ("hot_end", crate::n!("Hot end")),
    ("hot_end_1", crate::n!("Hot end T1")),
    ("hot_end_2", crate::n!("Hot end T2")),
    ("hot_end_3", crate::n!("Hot end T3")),
    ("hot_bed", crate::n!("Hot bed")),
    ("chamber", crate::n!("Chamber")),
];
/// The USB port: its baud rate and buffer, where it is a USB to serial converter (the CH340 of the
/// MKS Robin Nano V1.2)
const PORTS: &[(&str, &str)] =
    &[("port1", crate::n!("Serial port 1")), ("port2", crate::n!("Serial port 2")), ("usb", crate::n!("USB port"))];

/// The id of the panel collecting the parameters no other panel lists
pub const OTHER: &str = "other";

pub const PANELS: &[Panel] = &[
    Panel {
        id: "geometry",
        title: crate::n!("Machine geometry"),
        intro: crate::n!("The offset to origin (from the world origin to the homing point, where the end-stops are), the world size (the operating area, from the world origin), the home offset (the logical origin X0 Y0 Z0, from the world origin), the world center and the margin after the area (soft bounds). _WU values are World Units (magnitudes of the machine); _FU values are Frame Units (coordinates relative to the logical origin)."),
        columns: Columns::Axes,
        rows: &[
            Row::Vector("DEFAULT_WORLD_ORIGIN_WU"),
            Row::Vector("DEFAULT_WORLD_SIZE_FU"),
            Row::Vector("DEFAULT_HOME_OFFSET_FU"),
            Row::Vector("DEFAULT_WORLD_CENTER_FU"),
        ],
        scalars: &[],
    },
    Panel {
        id: "homing",
        title: crate::n!("End-stops and homing"),
        intro: crate::n!("Where each end-stop sits and how the homing (G28) finds it."),
        columns: Columns::Axes,
        rows: &[
            Row::Cells {
                label: crate::n!("End-stop at"),
                cells: &[("x", "X_HOME_TO_MAX"), ("y", "Y_HOME_TO_MAX")],
                choices: MIN_MAX,
                notes: &[("z", "min")],
            },
            Row::Cells {
                label: crate::n!("End-stop signal"),
                cells: &[("x", "X_ENDSTOP_INVERTED"), ("y", "Y_ENDSTOP_INVERTED"), ("z", "Z_ENDSTOP_INVERTED")],
                choices: SIGNAL,
                notes: &[],
            },
            Row::Vector("HOMING_FEED_RATE_PS"),
        ],
        scalars: &[
            "Z_ENDSTOP_ON_PROBE_PORT",
            "HOMING_XY_BUMP_MM",
            "HOMING_Z_BUMP_MM",
            "HOMING_Z_RAISE_MM",
            "HOMING_Z_MAX_TRAVEL_MM",
            "Z_AFTER_HOMING_MM",
            "HOMING_STEP_FREQUENCY_SCALE",
        ],
    },
    Panel {
        id: "offsets",
        title: crate::n!("Offsets"),
        intro: crate::n!("Frame Units (FU): coordinates and displacements relative to the frame. The tool to probe offset is where the probe is relative to the nozzle tip (the tool tip on a machine without a nozzle): Marlin's NOZZLE_TO_PROBE_OFFSET, settable at runtime with M851 and stored with M500. The laser/spindle tool offset, on an FDM printer with a laser or a spindle: where its tip is relative to the probe (to the nozzle tip without a probe), applied while that tool is selected (T1 with one extruder), settable with M218. And the Z probe point: where the probe touches the bed to home Z."),
        columns: Columns::Axes,
        rows: &[Row::Vector("DEFAULT_PROBE_OFFSET_FU"), Row::Vector("DEFAULT_LASER_SPINDLE_OFFSET_FU"), Row::Vector("DEFAULT_Z_PROBE_POINT_FU")],
        scalars: &["PROBE_DEPLOY_CLEARANCE_MM"],
    },
    Panel {
        id: "mesh",
        title: crate::n!("Bed mesh"),
        intro: crate::n!("The grid of the bed that G29 probes and M420 applies (with-mesh-leveling), and the height its correction fades out at."),
        columns: Columns::Axes,
        rows: &[],
        scalars: &["MESH_LEVELING_POINTS_X", "MESH_LEVELING_POINTS_Y", "MESH_LEVELING_INSET_MM", "MESH_LEVELING_FADE_HEIGHT_MM"],
    },
    Panel {
        id: "steps",
        title: crate::n!("Steps per mm"),
        intro: crate::n!("How many motor steps move each axis one millimetre: full steps per mm (pulleys, lead screws) times the micro-stepping of the driver."),
        columns: Columns::Axes,
        rows: &[
            Row::Vector("DEFAULT_UNITS_PER_WU"),
            Row::Vector("DEFAULT_MICRO_STEPS_PER_AXIS"),
            Row::Derived(Derived::StepsPerMm),
            Row::Derived(Derived::MmPerStep),
        ],
        scalars: &[],
    },
    Panel {
        id: "timing",
        title: crate::n!("Motion timing"),
        intro: crate::n!("The step clock and the sampling of the motion profile: the CPU budget of the motion."),
        columns: Columns::Axes,
        rows: &[],
        scalars: &[
            "STEP_PLANNER_CLOCK_FREQUENCY",
            "STEP_PULSE_MODE",
            "STEP_PULSE_WIDTH_NS",
            "STEP_DIR_HOLD_NS",
            "STEP_ENGINE_RING_ENTRIES",
            "MAX_STEP_RATE",
            "MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY",
            "SEGMENT_QUEUE_SIZE",
            "U_SEGMENT_QUEUE_SIZE",
            "MOTION_BROADCAST_CHANNEL_SIZE",
            "ARC_CHORD_TOLERANCE_STEPS",
        ],
    },
    Panel {
        id: "dynamics",
        title: crate::n!("Speed, acceleration and jerk"),
        intro: crate::n!("The limits of the motion planner (double S-curve): the top speed, acceleration and jerk of each axis."),
        columns: Columns::Axes,
        rows: &[
            Row::Vector("DEFAULT_MAX_SPEED_PS"),
            Row::Derived(Derived::StepRateSpeed),
            Row::Vector("DEFAULT_MAX_ACCEL_PS"),
            Row::Vector("DEFAULT_MAX_JERK_PS"),
        ],
        scalars: &["DEFAULT_TRAVEL_SPEED_PS", "DEFAULT_CORNER_SPEED_CHANGE_PS", "CLAMP_MAX_FEED_RATE"],
    },
    Panel {
        id: "drivers",
        title: crate::n!("Stepper drivers"),
        intro: crate::n!("The direction of each motor and the Trinamic driver settings."),
        columns: Columns::Axes,
        rows: &[
            Row::Cells {
                label: crate::n!("Motor direction"),
                cells: &[("x", "INVERT_X_DIR"), ("y", "INVERT_Y_DIR"), ("z", "INVERT_Z_DIR"), ("e", "INVERT_E_DIR")],
                choices: DIRECTION,
                notes: &[],
            },
            Row::Vector("TRINAMIC_RUN_CURRENT_MA"),
            Row::Vector("SERVO_DIRECTION"),
        ],
        scalars: &[
            "TRINAMIC_RSENSE_OHMS",
            "TRINAMIC_HOLD_MULTIPLIER",
            "TMC_INTERPOLATE_ALL_AXES",
            "TMC_INIT_VERIFY",
            "TRINAMIC_UART_BAUD_RATE",
            "TMC_CHECK_WHILE_MOVING",
            "TMC_CHECK_PERIOD_MS",
            "TMC_CHECK_IDLE_MS",
            "TMC_RETRY_PERIOD_MS",
        ],
    },
    Panel {
        id: "heaters",
        title: crate::n!("Heaters and thermistors"),
        intro: crate::n!("The thermistor of each heater (beta model) and its voltage divider, its maximum, its PID (M301, M304, M309; tune it with M303 in Verify and adjust) and the fan of the hot-end heat sink. The hot-ends of the extra extruders take those of the first one unless set."),
        columns: Columns::Fixed(HEATERS),
        rows: &[
            Row::Cells {
                label: crate::n!("Thermistor beta"),
                cells: &[
                    ("hot_end", "HOT_END_THERM_BETA"),
                    ("hot_end_1", "HOT_END_1_THERM_BETA"),
                    ("hot_end_2", "HOT_END_2_THERM_BETA"),
                    ("hot_end_3", "HOT_END_3_THERM_BETA"),
                    ("hot_bed", "HOT_BED_THERM_BETA"),
                    ("chamber", "CHAMBER_THERM_BETA"),
                ],
                choices: None,
                notes: &[],
            },
            Row::Cells {
                label: crate::n!("Nominal resistance (25 °C)"),
                cells: &[
                    ("hot_end", "HOT_END_THERM_NOMINAL_RESISTANCE"),
                    ("hot_end_1", "HOT_END_1_THERM_NOMINAL_RESISTANCE"),
                    ("hot_end_2", "HOT_END_2_THERM_NOMINAL_RESISTANCE"),
                    ("hot_end_3", "HOT_END_3_THERM_NOMINAL_RESISTANCE"),
                    ("hot_bed", "HOT_BED_THERM_NOMINAL_RESISTANCE"),
                    ("chamber", "CHAMBER_THERM_NOMINAL_RESISTANCE"),
                ],
                choices: None,
                notes: &[],
            },
            Row::Cells {
                label: crate::n!("Pull-up resistance"),
                cells: &[
                    ("hot_end", "HOT_END_THERM_PULL_UP_RESISTANCE"),
                    ("hot_end_1", "HOT_END_1_THERM_PULL_UP_RESISTANCE"),
                    ("hot_end_2", "HOT_END_2_THERM_PULL_UP_RESISTANCE"),
                    ("hot_end_3", "HOT_END_3_THERM_PULL_UP_RESISTANCE"),
                    ("hot_bed", "HOT_BED_THERM_PULL_UP_RESISTANCE"),
                    ("chamber", "CHAMBER_THERM_PULL_UP_RESISTANCE"),
                ],
                choices: None,
                notes: &[],
            },
            Row::Cells {
                label: crate::n!("PID Kp"),
                cells: &[
                    ("hot_end", "HOT_END_PID_KP"),
                    ("hot_end_1", "HOT_END_1_PID_KP"),
                    ("hot_end_2", "HOT_END_2_PID_KP"),
                    ("hot_end_3", "HOT_END_3_PID_KP"),
                    ("hot_bed", "HOT_BED_PID_KP"),
                    ("chamber", "CHAMBER_PID_KP"),
                ],
                choices: None,
                notes: &[],
            },
            Row::Cells {
                label: crate::n!("PID Ki"),
                cells: &[
                    ("hot_end", "HOT_END_PID_KI"),
                    ("hot_end_1", "HOT_END_1_PID_KI"),
                    ("hot_end_2", "HOT_END_2_PID_KI"),
                    ("hot_end_3", "HOT_END_3_PID_KI"),
                    ("hot_bed", "HOT_BED_PID_KI"),
                    ("chamber", "CHAMBER_PID_KI"),
                ],
                choices: None,
                notes: &[],
            },
            Row::Cells {
                label: crate::n!("PID Kd"),
                cells: &[
                    ("hot_end", "HOT_END_PID_KD"),
                    ("hot_end_1", "HOT_END_1_PID_KD"),
                    ("hot_end_2", "HOT_END_2_PID_KD"),
                    ("hot_end_3", "HOT_END_3_PID_KD"),
                    ("hot_bed", "HOT_BED_PID_KD"),
                    ("chamber", "CHAMBER_PID_KD"),
                ],
                choices: None,
                notes: &[],
            },
            Row::Cells {
                label: crate::n!("Max temperature (MAXTEMP)"),
                cells: &[("hot_end", "HOT_END_MAX_TEMP"), ("hot_bed", "HOT_BED_MAX_TEMP"), ("chamber", "CHAMBER_MAX_TEMP")],
                choices: None,
                notes: &[],
            },
            Row::Cells {
                label: crate::n!("ADC reference"),
                cells: &[("hot_end", "HOT_END_ADC_V_REF_DEFAULT_MV"), ("hot_bed", "HOT_BED_ADC_V_REF_DEFAULT_MV"), ("chamber", "CHAMBER_ADC_V_REF_DEFAULT_MV")],
                choices: None,
                notes: &[],
            },
            Row::Cells {
                label: crate::n!("ADC reference sample"),
                cells: &[("hot_end", "HOT_END_ADC_V_REF_DEFAULT_SAMPLE"), ("hot_bed", "HOT_BED_ADC_V_REF_DEFAULT_SAMPLE"), ("chamber", "CHAMBER_ADC_V_REF_DEFAULT_SAMPLE")],
                choices: None,
                notes: &[],
            },
        ],
        scalars: &["HOT_END_FAN_TEMP", "HOT_END_FAN_POWER", "FAN_LAYER_FULL_POWER_SPEED_PS"],
    },
    Panel {
        id: "extrusion",
        title: crate::n!("Extrusion"),
        intro: crate::n!("The filament, the pressure advance and the firmware retraction (G10/G11) of the extruder."),
        columns: Columns::Axes,
        rows: &[],
        scalars: &[
            "NUM_EXTRUDERS",
            "DEFAULT_FILAMENT_DIAMETER_MM",
            "DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT",
            "VOLUMETRIC_EXTRUDER_LIMIT_MAX",
            "DEFAULT_PRESSURE_ADVANCE_K",
            "DEFAULT_RETRACT_LENGTH_MM",
            "DEFAULT_RETRACT_SPEED_PS",
            "DEFAULT_RETRACT_Z_HOP_MM",
            "DEFAULT_RECOVER_EXTRA_MM",
            "DEFAULT_RECOVER_SPEED_PS",
        ],
    },
    Panel {
        id: "shaping",
        title: crate::n!("Input shaping"),
        intro: crate::n!("Cancels the ringing of the frame (M593): the resonance frequency and damping of X and Y."),
        columns: Columns::Axes,
        rows: &[
            Row::Cells {
                label: crate::n!("Frequency"),
                cells: &[("x", "DEFAULT_INPUT_SHAPING_FREQ_X"), ("y", "DEFAULT_INPUT_SHAPING_FREQ_Y")],
                choices: None,
                notes: &[],
            },
            Row::Cells {
                label: crate::n!("Damping ratio"),
                cells: &[("x", "DEFAULT_INPUT_SHAPING_DAMPING_X"), ("y", "DEFAULT_INPUT_SHAPING_DAMPING_Y")],
                choices: None,
                notes: &[],
            },
        ],
        scalars: &["DEFAULT_INPUT_SHAPING_TYPE"],
    },
    Panel {
        id: "communication",
        title: crate::n!("Communication"),
        intro: crate::n!("Serial ports, USB and buses."),
        columns: Columns::Fixed(PORTS),
        rows: &[
            Row::Cells {
                label: crate::n!("Baud rate"),
                cells: &[("port1", "SERIAL_PORT1_BAUD_RATE"), ("port2", "SERIAL_PORT2_BAUD_RATE"), ("usb", "SERIAL_USB_BAUD_RATE")],
                choices: None,
                notes: &[],
            },
            Row::Cells {
                label: crate::n!("RX buffer"),
                cells: &[
                    ("port1", "SERIAL_PORT1_RX_BUFFER_SIZE"),
                    ("port2", "SERIAL_PORT2_RX_BUFFER_SIZE"),
                    ("usb", "SERIAL_USB_RX_BUFFER_SIZE"),
                ],
                choices: None,
                notes: &[],
            },
        ],
        scalars: &["DISPLAY_CHANNEL", "HOST_CHANNEL", "SERIAL_USB_PACKET_SIZE", "SPI_FREQUENCY", "SDIO_FREQUENCY", "I2C_FREQUENCY"],
    },
    Panel {
        id: "system",
        title: crate::n!("System"),
        intro: crate::n!("Identity, power, watchdog, memory and the sizes of the internal channels."),
        columns: Columns::Axes,
        rows: &[],
        scalars: &[
            "MACHINE_TYPE",
            "PSU_POWERUP_DELAY_MS",
            "WATCHDOG_TIMEOUT_US",
            "PROCESSOR_SYS_CK_MHZ",
            "SD_CARD_MAX_FILES",
            "SD_CARD_MAX_DIRS",
            "MAX_HEAP_SIZE_BYTES",
            "MAX_EXPECTED_STATIC_ALLOC_BYTES",
            "MOTION_READY_TIMEOUT_MS",
            "DEFER_CHANNEL_SIZE",
            "EVENT_BUS_NUM_SUBSCRIBERS",
            "WORLD_UNIT_MAGNITUDE",
            "SPACE_UNIT_MAGNITUDE",
            "PHYSICAL_UNIT_MAGNITUDE",
        ],
    },
    Panel {
        id: OTHER,
        title: crate::n!("Other"),
        intro: crate::n!("Parameters of this build that no panel above lists yet."),
        columns: Columns::Axes,
        rows: &[],
        scalars: &[],
    },
];

pub fn panel(id: &str) -> Option<&'static Panel> {
    PANELS.iter().find(|p| p.id == id)
}

/// The panel showing a parameter ([OTHER] if none lists it)
pub fn panel_of(param: &str) -> &'static Panel {
    // The inputs of the geometry editor that are not parameters (the margin after the area)
    if crate::geometry::INPUTS.contains(&param) {
        return panel("geometry").expect("the geometry panel");
    }
    PANELS.iter().find(|p| p.contains(param)).unwrap_or_else(|| panel(OTHER).expect("the Other panel"))
}

/// Sorts axis keys in the column order (X, Y, Z, E, ...); unknown keys last
pub fn axis_order(axis: &str) -> usize {
    AXIS_COLUMNS.iter().position(|a| *a == axis).unwrap_or(usize::MAX)
}

/// A value a parameter can take, when it is one of a few
pub struct Choice {
    pub value: &'static str,
    pub label: &'static str,
    /// The feature that must be on for it (the port compiled in)
    pub feature: Option<&'static str>,
}

/// The communication channels of the firmware (`hwa::CommChannel::from_name`)
pub const CHANNEL_CHOICES: &[Choice] = &[
    Choice { value: "serial-usb", label: crate::n!("USB serial"), feature: Some("with-serial-usb") },
    Choice { value: "serial-port-1", label: crate::n!("Serial port 1"), feature: Some("with-serial-port-1") },
    Choice { value: "serial-port-2", label: crate::n!("Serial port 2"), feature: Some("with-serial-port-2") },
    Choice { value: "internal", label: crate::n!("None (the log only)"), feature: None },
];

/// The values a parameter can take, when it is one of a few (a select instead of a text field)
pub fn param_choices(name: &str) -> Option<&'static [Choice]> {
    match name {
        "DISPLAY_CHANNEL" | "HOST_CHANNEL" => Some(CHANNEL_CHOICES),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Catalog;
    use crate::catalog::ParamKind;
    use std::collections::BTreeSet;

    #[test]
    fn resolution_has_at_least_six_decimals() {
        assert_eq!(Derived::MmPerStep.format(1.0 / 80.0), "0.012500");
        assert_eq!(Derived::MmPerStep.format(1.0 / 400.0), "0.002500");
        assert_eq!(Derived::MmPerStep.format(1.0 / 3200.0), "0.0003125");
        assert_eq!(Derived::MmPerStep.format(1.0 / 93.0), "0.010753");
        assert_eq!(Derived::StepsPerMm.format(80.0), "80");
        assert_eq!(Derived::StepsPerMm.format(93.5), "93.5");
    }

    fn real_catalog() -> Catalog {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../catalog/catalog.json");
        Catalog::from_json(&std::fs::read_to_string(path).expect("catalog.json")).expect("a valid catalog")
    }

    #[test]
    fn every_parameter_of_the_catalog_has_its_panel() {
        let catalog = real_catalog();
        let unplaced: Vec<&str> =
            catalog.params.iter().map(|p| p.name.as_str()).filter(|n| panel_of(n).id == OTHER).collect();
        assert!(unplaced.is_empty(), "parameters in no panel: {unplaced:?}");
    }

    #[test]
    fn every_listed_parameter_exists_once_with_the_right_shape() {
        let catalog = real_catalog();
        let mut seen = BTreeSet::new();
        for panel in PANELS {
            for row in panel.rows {
                match row {
                    Row::Vector(name) => {
                        assert_eq!(panel.columns, Columns::Axes, "{name}: vectors go in an axis matrix");
                        let p = catalog.param(name).unwrap_or_else(|| panic!("{name} not in the catalog"));
                        assert!(matches!(p.kind, ParamKind::Vector { .. }), "{name} is not a vector");
                    }
                    Row::Cells { cells, choices, .. } => {
                        for (column, name) in *cells {
                            let p = catalog.param(name).unwrap_or_else(|| panic!("{name} not in the catalog"));
                            assert!(matches!(p.kind, ParamKind::Scalar { .. }), "{name} is not a scalar");
                            if choices.is_some() {
                                assert!(matches!(&p.kind, ParamKind::Scalar { ty } if ty == "bool"), "{name}: choices need a bool");
                            }
                            match panel.columns {
                                Columns::Axes => assert!(AXIS_COLUMNS.contains(column), "{name}: unknown axis {column}"),
                                Columns::Fixed(cols) => assert!(cols.iter().any(|(k, _)| k == column), "{name}: unknown column {column}"),
                            }
                        }
                    }
                    Row::Derived(_) => {}
                }
            }
            for name in panel.scalars {
                let p = catalog.param(name).unwrap_or_else(|| panic!("{name} not in the catalog"));
                assert!(matches!(p.kind, ParamKind::Scalar { .. }), "{name} is not a scalar");
            }
            for name in panel.params() {
                assert!(seen.insert(name), "{name} is in two panels");
            }
        }
    }

    #[test]
    fn panel_ids_are_unique_and_other_is_last() {
        let ids: BTreeSet<&str> = PANELS.iter().map(|p| p.id).collect();
        assert_eq!(ids.len(), PANELS.len());
        assert_eq!(PANELS.last().unwrap().id, OTHER);
        assert_eq!(panel_of("DEFAULT_WORLD_SIZE_FU").id, "geometry");
        assert_eq!(panel_of("X_HOME_TO_MAX").id, "homing");
        assert_eq!(panel_of("NOT_A_PARAM").id, OTHER);
    }
}

