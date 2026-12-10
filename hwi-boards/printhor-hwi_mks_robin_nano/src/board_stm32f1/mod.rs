//! HWI module for MKS Robin Nano V1.2
//!
//! STM32F103VET6: Cortex-M3 @ 72 MHz (no FPU), 512 KB of flash, 64 KB of RAM.
//! <https://github.com/embassy-rs/stm32-data-generated/blob/main/data/chips/STM32F103VE.json>
//!
//! The pinout follows Marlin's `pins_MKS_ROBIN_NANO_common.h`. The SD card is on SDIO
//! (`sd-card-uses-sdio`). Not on this board (the build stops with a message): native USB (its USB
//! port is a CH340 on serial port 1), SPI, EEPROM, I2C and a second fan. The TMC2208/TMC2209
//! drivers in UART mode need a wire from each PDN_UART to the WiFi header (the sockets have no UART
//! line: see the README).
//!
//! The defaults are those of the machine this board is in: a Two Trees Sapphire Pro (Core-XY, 235 mm
//! cube, BLTouch homing Z, the drivers on the WiFi header), as its Klipper configuration. Every one
//! is a build-time parameter (Printhor Studio, `firmwares/SapphirePro-mks_robin_nano_v1_2.conf`).

#[cfg(feature = "with-chamber")]
compile_error!("MKS Robin Nano V1.2: the chamber (`with-chamber`) is not implemented on this board yet (only the V3.1, on HE1 + TH2)");
#[cfg(multi_extruder)]
compile_error!("MKS Robin Nano V1.2: more than one extruder (`NUM_EXTRUDERS`) is not implemented on this board yet (only the V3.1, on E1 + HE1 + TH2)");

use hwa::HwiContract;
use printhor_hwa_common as hwa;

pub(crate) mod comm;
pub(crate) mod device;
pub(crate) mod io;

// The motion on its own core needs a second core: the STM32F103 has one
#[cfg(feature = "with-motion-core")]
compile_error!("MKS Robin Nano V1.2: `with-motion-core` needs a dual-core MCU and the STM32F103 has a single core (only the SKR Pico implements it)");
pub(crate) mod types;

#[cfg(feature = "step-engine-dma")]
compile_error!("MKS Robin Nano V1.2: no step engine yet (`step-engine-dma`): only the V3.1 has one");

// The USB port of the board is a CH340 on USART3, the serial port 1 too: one port with two names
#[cfg(all(feature = "with-serial-usb", feature = "with-serial-port-1"))]
compile_error!("MKS Robin Nano V1.2: its USB port is a CH340 on USART3 (PB10, PB11), which is the serial port 1 too: enable one of `with-serial-usb` or `with-serial-port-1`");
#[cfg(feature = "with-spi")]
compile_error!("MKS Robin Nano V1.2: SPI is not implemented on this board yet (its SD card is on SDIO: `sd-card-uses-sdio`)");
#[cfg(any(feature = "sd-card-uses-spi", all(feature = "with-sd-card", not(all(feature = "sd-card-uses-sdio", feature = "with-sdio")))))]
compile_error!("MKS Robin Nano V1.2: its SD card is on SDIO: enable `sd-card-uses-sdio` (it brings `with-sdio`), not `sd-card-uses-spi`");

/// The SDIO clock once the card is initialized (the identification runs at 400 kHz): 72 MHz /
/// (2 + divider). 2.4 MHz on 4 lines is ~1.2 MB/s, far beyond what a print job reads, and slow
/// enough for the polled FIFO (see `io::sd_card`). Overridable at build time with the
/// `SDIO_FREQUENCY` environment variable
#[cfg(feature = "with-sd-card")]
#[const_env::env_item("SDIO_FREQUENCY")]
const SDIO_FREQUENCY: u32 = 2_400_000;

/// The baud rate of the USB port (`with-serial-usb`): the board has no native USB, its USB port is
/// a CH340 (USB to UART) on USART3. Overridable at build time with the `SERIAL_USB_BAUD_RATE`
/// environment variable
#[cfg(feature = "with-serial-usb")]
#[const_env::env_item("SERIAL_USB_BAUD_RATE")]
const SERIAL_USB_BAUD_RATE: u32 = 115200;
/// The receive buffer of the USB port (`with-serial-usb`, the CH340 on USART3), filled by DMA.
/// Overridable at build time with the `SERIAL_USB_RX_BUFFER_SIZE` environment variable
#[cfg(feature = "with-serial-usb")]
#[const_env::env_item("SERIAL_USB_RX_BUFFER_SIZE")]
const SERIAL_USB_RX_BUFFER_SIZE: usize = 128;
#[cfg(feature = "with-i2c")]
compile_error!("MKS Robin Nano V1.2: I2C is not implemented on this board yet");
// PB0 (HEATER2) is FAN1 for Marlin with a single hot-end, and the coolant output here: one or the other
#[cfg(all(feature = "with-fan-extra-1", feature = "with-coolant"))]
compile_error!("MKS Robin Nano V1.2: the extra fan and the coolant share the HEATER2 output (PB0, Marlin's FAN1): enable one of `with-fan-extra-1` or `with-coolant`");
#[cfg(any(feature = "with-motion-broadcast", feature = "with-motion-anthropomorphic-kinematics", feature = "with-motion-delta-kinematics"))]
compile_error!("MKS Robin Nano V1.2: cartesian and Core-XY kinematics only");
// The UART of the X and Y drivers is wired to the TX and RX of the WiFi header (USART1)
#[cfg(all(feature = "with-trinamic", feature = "with-serial-port-2"))]
compile_error!("MKS Robin Nano V1.2: the UART of the X and Y drivers (`with-trinamic`) and the serial port 2 share the WiFi header (PA10, PA9): enable one of them");

//#region "Machine defaults: directions, end-stops and homing (Two Trees Sapphire Pro)"

// The contract reads these variables too (`printhor_hwa_common::contract`), with `false` for every
// one: the board has its own defaults, those of its machine, still overridable at build time

/// The X motor (motor A of Core-XY: X + Y) turns the other way round: DIR inverted (Klipper's
/// `dir_pin: !PE2`)
#[cfg(feature = "with-x-axis")]
#[const_env::env_item("INVERT_X_DIR")]
const INVERT_X_DIR: bool = true;
/// The Y motor (motor B of Core-XY: X - Y): DIR inverted (Klipper's `dir_pin: !PB9`)
#[cfg(feature = "with-y-axis")]
#[const_env::env_item("INVERT_Y_DIR")]
const INVERT_Y_DIR: bool = true;
/// The Z motor: DIR inverted (Klipper's `dir_pin: !PB4`)
#[cfg(feature = "with-z-axis")]
#[const_env::env_item("INVERT_Z_DIR")]
const INVERT_Z_DIR: bool = true;
/// The extruder (Klipper's `dir_pin: PD3`)
#[cfg(feature = "with-e-axis")]
#[const_env::env_item("INVERT_E_DIR")]
const INVERT_E_DIR: bool = false;

/// The X and Y end-stops read low when triggered (Klipper's `!PA15`, `!PA12`): the line rests
/// high, held up by the pull-up of the input
#[cfg(all(feature = "with-endstops", feature = "with-x-axis"))]
#[const_env::env_item("X_ENDSTOP_INVERTED")]
const X_ENDSTOP_INVERTED: bool = true;
#[cfg(all(feature = "with-endstops", feature = "with-y-axis"))]
#[const_env::env_item("Y_ENDSTOP_INVERTED")]
const Y_ENDSTOP_INVERTED: bool = true;
/// The Z- end-stop is the signal of the BLTouch: high when triggered (Klipper's `^PA11`)
#[cfg(all(feature = "with-endstops", feature = "with-z-axis"))]
#[const_env::env_item("Z_ENDSTOP_INVERTED")]
const Z_ENDSTOP_INVERTED: bool = false;

/// X homes to the left (Klipper's `position_endstop: 0`)
#[cfg(feature = "with-x-axis")]
#[const_env::env_item("X_HOME_TO_MAX")]
const X_HOME_TO_MAX: bool = false;
/// Y homes to the back: the end-stop at the maximum (Klipper's `position_endstop: 235`, its
/// `position_max`)
#[cfg(feature = "with-y-axis")]
#[const_env::env_item("Y_HOME_TO_MAX")]
const Y_HOME_TO_MAX: bool = true;

/// [HwiContract::STEPPER_DIR_INVERTED] from the `INVERT_*_DIR` above
#[cfg(feature = "with-motion")]
const STEPPER_DIR_INVERTED: hwa::CoordSel = const {
    #[allow(unused_mut)]
    let mut motors = hwa::CoordSel::empty();
    #[cfg(feature = "with-x-axis")]
    if INVERT_X_DIR {
        motors = motors.union(hwa::CoordSel::X);
    }
    #[cfg(feature = "with-y-axis")]
    if INVERT_Y_DIR {
        motors = motors.union(hwa::CoordSel::Y);
    }
    #[cfg(feature = "with-z-axis")]
    if INVERT_Z_DIR {
        motors = motors.union(hwa::CoordSel::Z);
    }
    #[cfg(feature = "with-e-axis")]
    if INVERT_E_DIR {
        motors = motors.union(hwa::CoordSel::E);
    }
    motors
};

/// [HwiContract::ENDSTOP_INVERTED] from the `*_ENDSTOP_INVERTED` above
#[cfg(feature = "with-motion")]
const ENDSTOP_INVERTED: hwa::CoordSel = const {
    #[allow(unused_mut)]
    let mut axes = hwa::CoordSel::empty();
    #[cfg(all(feature = "with-endstops", feature = "with-x-axis"))]
    if X_ENDSTOP_INVERTED {
        axes = axes.union(hwa::CoordSel::X);
    }
    #[cfg(all(feature = "with-endstops", feature = "with-y-axis"))]
    if Y_ENDSTOP_INVERTED {
        axes = axes.union(hwa::CoordSel::Y);
    }
    #[cfg(all(feature = "with-endstops", feature = "with-z-axis"))]
    if Z_ENDSTOP_INVERTED {
        axes = axes.union(hwa::CoordSel::Z);
    }
    axes
};

/// [HwiContract::HOMING_TO_MAX] from `X_HOME_TO_MAX` and `Y_HOME_TO_MAX` above
#[cfg(feature = "with-motion")]
const HOMING_TO_MAX: hwa::CoordSel = const {
    #[allow(unused_mut)]
    let mut axes = hwa::CoordSel::empty();
    #[cfg(feature = "with-x-axis")]
    if X_HOME_TO_MAX {
        axes = axes.union(hwa::CoordSel::X);
    }
    #[cfg(feature = "with-y-axis")]
    if Y_HOME_TO_MAX {
        axes = axes.union(hwa::CoordSel::Y);
    }
    axes
};

//#endregion

#[global_allocator]
static HEAP: embedded_alloc::LlffHeap = embedded_alloc::LlffHeap::empty();

/// The channel of the M117 messages (the display): `serial-usb`, `serial-port-1`, `serial-port-2` or
/// `internal` (no port). Overridable at build time with the `DISPLAY_CHANNEL` environment variable.
/// The touch screen of the board is a parallel (FSMC) display: printhor does not drive it
#[const_env::env_item("DISPLAY_CHANNEL")]
const DISPLAY_CHANNEL: &str = "internal";

/// The channel of the M118 messages (the host): `serial-usb`, `serial-port-1`, `serial-port-2` or
/// `internal` (no port). Overridable at build time with the `HOST_CHANNEL` environment variable
#[cfg(feature = "with-serial-usb")]
#[const_env::env_item("HOST_CHANNEL")]
const HOST_CHANNEL: &str = "serial-usb";
/// The channel of the M118 messages (the host): `serial-usb`, `serial-port-1`, `serial-port-2` or
/// `internal` (no port). Overridable at build time with the `HOST_CHANNEL` environment variable
#[cfg(all(not(feature = "with-serial-usb"), feature = "with-serial-port-1"))]
#[const_env::env_item("HOST_CHANNEL")]
const HOST_CHANNEL: &str = "serial-port-1";
/// The channel of the M118 messages (the host): `serial-usb`, `serial-port-1`, `serial-port-2` or
/// `internal` (no port). Overridable at build time with the `HOST_CHANNEL` environment variable
#[cfg(not(any(feature = "with-serial-usb", feature = "with-serial-port-1")))]
#[const_env::env_item("HOST_CHANNEL")]
const HOST_CHANNEL: &str = "internal";

pub struct Contract;
impl HwiContract for Contract {
    /// The target [hwa::CommChannel] for M117 (display): the `DISPLAY_CHANNEL` build parameter
    const DISPLAY_CHANNEL: hwa::CommChannel = hwa::CommChannel::from_name(DISPLAY_CHANNEL);
    /// The target [hwa::CommChannel] for M118 (host): the `HOST_CHANNEL` build parameter
    const HOST_CHANNEL: hwa::CommChannel = hwa::CommChannel::from_name(HOST_CHANNEL);

    //#region "Board specific constants"

    /// Machine name reported to hosts and displays (M115 `MACHINE_TYPE`). Overridable at build
    /// time with the `MACHINE_TYPE` environment variable (see `.cargo/config.toml`)
    #[const_env::env_item("MACHINE_TYPE")]
    const MACHINE_TYPE: &'static str = "MKS";
    const MACHINE_BOARD: &'static str = "MKS_ROBIN_NANO_V1.2";
    /// ARM Cortex M3 @72MHZ, 64kB SRAM, 512kB Program
    const MACHINE_PROCESSOR: &'static str = "STM32F103VET6";

    const PROCESSOR_SYS_CK_MHZ: u32 = 72_000_000;

    //#endregion

    //#region "Watchdog settings"

    #[const_env::env_item("WATCHDOG_TIMEOUT_US")]
    const WATCHDOG_TIMEOUT_US: u32 = 10_000_000;

    //#endregion

    //#region "Memory management/tracking settings"

    #[const_env::env_item("MAX_HEAP_SIZE_BYTES")]
    const MAX_HEAP_SIZE_BYTES: usize = 1024;

    #[const_env::env_item("MAX_EXPECTED_STATIC_ALLOC_BYTES")]
    const MAX_EXPECTED_STATIC_ALLOC_BYTES: usize = 16384;

    fn heap_current_size() -> usize {
        HEAP.used()
    }

    //#endregion

    //#region "Feature [with-motion] settings"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            // Cartesian or Core-XY (the others stop the build above). The machine: a Two Trees
            // Sapphire Pro (Core-XY), as its Klipper configuration (`[stepper_*]`, `[printer]`,
            // `[bltouch]`, `[safe_z_home]`)

                    /// The directions of the motors (`INVERT_*_DIR`, above)
                    const STEPPER_DIR_INVERTED: hwa::CoordSel = STEPPER_DIR_INVERTED;
                    /// The end-stops read low when triggered: X and Y (`*_ENDSTOP_INVERTED`, above)
                    const ENDSTOP_INVERTED: hwa::CoordSel = ENDSTOP_INVERTED;
                    /// Y homes to the back (`*_HOME_TO_MAX`, above)
                    const HOMING_TO_MAX: hwa::CoordSel = HOMING_TO_MAX;

                    /// The travel of the Sapphire Pro: 235 mm on every axis (Klipper's
                    /// `position_max`), from the homing point at 0
                    const DEFAULT_WORLD_SIZE_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_WORLD_SIZE_FU", x=235.0, y=235.0, z=235.0)
                    };

                    /// The center of the world size box
                    const DEFAULT_WORLD_CENTER_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_WORLD_CENTER_FU", x=117.5, y=117.5, z=117.5)
                    };

                    /// Tool to probe offset (`M851`): the BLTouch 30 mm left of the nozzle and 10 mm to
                    /// the front, triggering 1.864 mm below it (Klipper's `x_offset`, `y_offset` and
                    /// the `z_offset` of its `SAVE_CONFIG`, as Marlin's `NOZZLE_TO_PROBE_OFFSET`).
                    /// Adjust Z with `M851 Z` (a lower value: the nozzle closer to the bed)
                    const DEFAULT_PROBE_OFFSET_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_PROBE_OFFSET_FU", x=-30.0, y=-10.0, z=-1.864)
                    };

                    /// Where the BLTouch touches the bed to home Z: Klipper's `home_xy_position`
                    /// (112, 122, the nozzle) plus the probe offset
                    #[cfg(feature = "with-probe")]
                    const DEFAULT_Z_PROBE_POINT_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_Z_PROBE_POINT_FU", x=82.0, y=112.0)
                    };

                    /// Klipper's `homing_speed`: 75 mm/s on X and Y (375 full steps/s), 5 mm/s on Z
                    /// (500 full steps/s); the slow approaches a half (X, Y) and a quarter (Z)
                    const HOMING_FEED_RATE_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "HOMING_FEED_RATE_PS", x=75.0, y=75.0, z=5.0)
                    };

                    /// Klipper's `max_velocity` and `max_z_velocity`; the extruder, Klipper's default
                    /// for this one (`max_velocity` × 4·nozzle² / filament area). With the 40 kHz step
                    /// clock: X/Y 130 mm/s (184 mm/s of a Core-XY motor on the diagonal) is 14.7 kHz at
                    /// 80 steps/mm, Z 10 mm/s is 16 kHz at 1600 steps/mm, E 35 mm/s is 14 kHz at 400
                    /// steps/mm
                    const DEFAULT_MAX_SPEED_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_SPEED_PS", x=130.0, y=130.0, z=10.0, e=35.0)
                    };

                    /// Klipper's `max_accel` and `max_z_accel`; the extruder, its default for this one
                    const DEFAULT_MAX_ACCEL_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_ACCEL_PS", x=2500.0, y=2500.0, z=80.0, e=665.0)
                    };

                    const DEFAULT_MAX_JERK_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_JERK_PS", x=40000.0, y=40000.0, z=2000.0, e=200000.0)
                    };

                    /// The moves without a feed rate: the top speed of X and Y
                    const DEFAULT_TRAVEL_SPEED_PS: hwa::math::Real = const {
                        hwa::make_real!(env = "DEFAULT_TRAVEL_SPEED_PS", 130.0)
                    };

                    /// Klipper's `square_corner_velocity`
                    const DEFAULT_CORNER_SPEED_CHANGE_PS: hwa::math::Real = hwa::make_real!(env = "DEFAULT_CORNER_SPEED_CHANGE_PS", 8.0);

                    /// Full steps per mm, as Klipper's `rotation_distance` (200 steps per turn): GT2
                    /// belt and 20T pulleys (40 mm), a 2 mm lead screw, and the extruder geared 50:17
                    /// (23.52 mm): 5, 100 and 25.01
                    const DEFAULT_UNITS_PER_WU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_UNITS_PER_WU", x=5.0, y=5.0, z=100.0, e=25.01)
                    };

                    /// With the UART (`with-trinamic`), set in each driver: 16, interpolated to 256 by
                    /// the drivers (`TMC_INTERPOLATE_ALL_AXES`). The steps fall on the ticks of the
                    /// 40 kHz step clock: at most one every two ticks, so that they stay even (the
                    /// interpolation times the micro-steps by the last interval). Klipper's 128 (X, Y)
                    /// would be 117 kHz on a Core-XY motor at 130 mm/s, its 32 (Z) 32 kHz at 10 mm/s
                    #[cfg(feature = "with-trinamic")]
                    const DEFAULT_MICRO_STEPS_PER_AXIS: hwa::math::TVector<u16> = const {
                        hwa::make_vector!(env = "DEFAULT_MICRO_STEPS_PER_AXIS", x=16, y=16, z=16, e=16)
                    };

                    /// Standalone drivers: set by their MS1 and MS2 pins, both low on the sockets wired
                    /// for the UART (the address 0): 8 on the TMC2208 and the TMC2209
                    #[cfg(not(feature = "with-trinamic"))]
                    const DEFAULT_MICRO_STEPS_PER_AXIS: hwa::math::TVector<u16> = const {
                        hwa::make_vector!(env = "DEFAULT_MICRO_STEPS_PER_AXIS", x=8, y=8, z=8, e=8)
                    };

                    // The F103 has no FPU: the motion math is soft-float, as on the SKR Mini E3 (Cortex-M0+
                    // @ 64 MHz). Its step clock and sampling rates are the starting point here: 40 kHz
                    // and 125 Hz (see the board README)
                    #[const_env::env_item("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY")]
                    const MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY: u32 = 125;

                    /// The arcs and Bézier curves within 1 step instead of 0.2, as the SKR Mini E3: its
                    /// soft-float planner cannot keep up with the many short moves of the small radii of
                    /// arc-fitted G-code at 0.2
                    #[cfg(any(feature = "with-arcs", feature = "with-beziers"))]
                    #[const_env::env_item("ARC_CHORD_TOLERANCE_STEPS")]
                    const ARC_CHORD_TOLERANCE_STEPS: f32 = 1.0;

                    #[const_env::env_item("STEP_PLANNER_CLOCK_FREQUENCY")]
                    const STEP_PLANNER_CLOCK_FREQUENCY: u32 = 40_000;

                    #[const_env::env_item("SEGMENT_QUEUE_SIZE")]
                    const SEGMENT_QUEUE_SIZE: u8 = 10;
        }
    }

    //#endregion

    //#region "Trinamic"
    cfg_if::cfg_if! {
        if #[cfg(feature = "with-trinamic")] {
            // The TMC2209 detects the baud rate of its UART from ~9600 baud up (1200 is never
            // answered). The UART is bit-banged by an async task, whose wake-up latency is a
            // fraction of the bit time: at 19200 (Marlin's TMC_BAUD_RATE) the replies were
            // misread every few seconds (the sync byte 0x05 read as 0x07), at 9600 never (measured
            // on the board, 2026-11-27)
            #[const_env::env_item("TRINAMIC_UART_BAUD_RATE")]
            const TRINAMIC_UART_BAUD_RATE: u32 = 9600;
            type TrinamicUartDevice = device::TrinamicUart;

            /// The sense resistor of the TMC2208 / TMC2209 step sticks (0R11), as Klipper's
            /// default `sense_resistor`
            #[const_env::env_item("TRINAMIC_RSENSE_OHMS")]
            const TRINAMIC_RSENSE_OHMS: f32 = 0.11;

            /// mA RMS, as Klipper's `run_current` of the Sapphire Pro: 0.7 A on X, Y and Z, 0.4 A
            /// on the extruder. Without it the drivers keep the current of their VREF pin
            const TRINAMIC_RUN_CURRENT_MA: hwa::math::TVector<u16> = const {
                hwa::make_vector!(env = "TRINAMIC_RUN_CURRENT_MA", x=700, y=700, z=700, e=400)
            };

            /// The standstill current, a fraction of the run current: none less, as Klipper without
            /// a `hold_current` (Marlin's `HOLD_MULTIPLIER` is 0.5: cooler motors at rest)
            #[const_env::env_item("TRINAMIC_HOLD_MULTIPLIER")]
            const TRINAMIC_HOLD_MULTIPLIER: f32 = 1.0;
        }
    }

    //#endregion

    //#region Constant settings for with-hot-end feature [...]

    cfg_if::cfg_if! {
        if #[cfg(feature="with-hot-end")] {
            // 4.7K pull-up to 3.3V (VDDA), NTC to GND. The conversion is ratiometric, so the
            // reference is the full scale of the 12 bits ADC.
            #[const_env::env_item("HOT_END_ADC_V_REF_DEFAULT_MV")]
            const HOT_END_ADC_V_REF_DEFAULT_MV: u16 = 3300;

            #[const_env::env_item("HOT_END_ADC_V_REF_DEFAULT_SAMPLE")]
            const HOT_END_ADC_V_REF_DEFAULT_SAMPLE: u16 = 4095;

            /// NTC 100K B3950
            #[const_env::env_item("HOT_END_THERM_BETA")]
            const HOT_END_THERM_BETA: f32 = 3950.0;

            #[const_env::env_item("HOT_END_THERM_NOMINAL_RESISTANCE")]
            const HOT_END_THERM_NOMINAL_RESISTANCE: f32 = 100000.0;

            /// The pull-up of TH1 on the board: R56, 4.7 kΩ to +3V3 (schematic and BOM of the MKS
            /// Robin Nano V1.2_004; R53, 100 Ω, in series to PC1 and C40, 10 µF, to ground). Not the
            /// internal pull-up of the MCU: an analog input has none
            #[const_env::env_item("HOT_END_THERM_PULL_UP_RESISTANCE")]
            const HOT_END_THERM_PULL_UP_RESISTANCE: f32 = 4700.0;

            /// The PID of the Sapphire Pro hot-end, as tuned by Klipper (its `SAVE_CONFIG`: the
            /// same units as Marlin's `M301`). Tune it again with `M303 E0 S210 C8`
            #[const_env::env_item("HOT_END_PID_KP")]
            const HOT_END_PID_KP: f32 = 13.284;
            #[const_env::env_item("HOT_END_PID_KI")]
            const HOT_END_PID_KI: f32 = 0.447;
            #[const_env::env_item("HOT_END_PID_KD")]
            const HOT_END_PID_KD: f32 = 98.636;
        }
    }
    cfg_if::cfg_if! {
        if #[cfg(feature="with-hot-bed")] {
            // 4.7K pull-up to 3.3V (VDDA), NTC to GND. The conversion is ratiometric, so the
            // reference is the full scale of the 12 bits ADC.
            #[const_env::env_item("HOT_BED_ADC_V_REF_DEFAULT_MV")]
            const HOT_BED_ADC_V_REF_DEFAULT_MV: u16 = 3300;

            #[const_env::env_item("HOT_BED_ADC_V_REF_DEFAULT_SAMPLE")]
            const HOT_BED_ADC_V_REF_DEFAULT_SAMPLE: u16 = 4095;

            /// NTC 100K B3950
            #[const_env::env_item("HOT_BED_THERM_BETA")]
            const HOT_BED_THERM_BETA: f32 = 3950.0;

            #[const_env::env_item("HOT_BED_THERM_NOMINAL_RESISTANCE")]
            const HOT_BED_THERM_NOMINAL_RESISTANCE: f32 = 100000.0;

            /// The pull-up of TB on the board: R55, 4.7 kΩ to +3V3 (schematic and BOM of the MKS
            /// Robin Nano V1.2_004; R52, 100 Ω, in series to PC0 and C39, 10 µF, to ground)
            #[const_env::env_item("HOT_BED_THERM_PULL_UP_RESISTANCE")]
            const HOT_BED_THERM_PULL_UP_RESISTANCE: f32 = 4700.0;

            /// Klipper's `max_temp` of the bed of the Sapphire Pro
            #[const_env::env_item("HOT_BED_MAX_TEMP")]
            const HOT_BED_MAX_TEMP: f32 = 130.0;

            /// The PID of the Sapphire Pro bed, as tuned by Klipper (`M304` units). Tune it again
            /// with `M303 E-1 S60 C8`
            #[const_env::env_item("HOT_BED_PID_KP")]
            const HOT_BED_PID_KP: f32 = 69.370;
            #[const_env::env_item("HOT_BED_PID_KI")]
            const HOT_BED_PID_KI: f32 = 1.253;
            #[const_env::env_item("HOT_BED_PID_KD")]
            const HOT_BED_PID_KD: f32 = 959.913;
        }
    }

    //#endregion

    //#region Customization of Mutex types [...]

    type EventBusPubSubMutexType = types::EventBusPubSubMutexType;
    type WatchDogMutexStrategy = types::WatchDogMutexStrategy;

    cfg_if::cfg_if! {
        if #[cfg(any(feature = "with-motion", feature = "with-hot-end", feature = "with-hot-bed"))] {
            type DeferChannelMutexType = types::DeferChannelMutexType;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            type StepActuatorMutexType = types::StepActuatorMutexType;
            type MotionSignalMutexType = types::MotionSignalMutexType;
            type MotionRingBufferMutexType = types::MotionRingBufferMutexType;
            type MotionConfigMutexType = types::MotionConfigMutexType;
            type MotionStatusMutexType = types::MotionStatusMutexType;
            type MotionDriverMutexType = types::MotionDriverMutexType;
        }
    }

    //#endregion

    //#region Locking strategies for shared devices/controllers/adaptors [...]
    type EventBusMutexStrategy = types::EventBusMutexStrategy;

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-serial-usb")] {
            /// The USB port of the board: the CH340 on USART3 (see `io::serial_usb`)
            type SerialUsbTx = types::SerialUsbTxMutexStrategy;
            type SerialUsbRx = device::SerialUsbRx;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-serial-port-1")] {
            #[const_env::env_item("SERIAL_PORT1_BAUD_RATE")]
            const SERIAL_PORT1_BAUD_RATE: u32 = 115200;
            #[const_env::env_item("SERIAL_PORT1_RX_BUFFER_SIZE")]
            const SERIAL_PORT1_RX_BUFFER_SIZE: usize = 128;

            type SerialPort1Tx = types::SerialPort1TxMutexStrategy;
            type SerialPort1Rx = device::SerialPort1Rx;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-serial-port-2")] {
            #[const_env::env_item("SERIAL_PORT2_BAUD_RATE")]
            const SERIAL_PORT2_BAUD_RATE: u32 = 115200;
            #[const_env::env_item("SERIAL_PORT2_RX_BUFFER_SIZE")]
            const SERIAL_PORT2_RX_BUFFER_SIZE: usize = 128;

            type SerialPort2Tx = types::SerialPort2TxMutexStrategy;
            type SerialPort2Rx = device::SerialPort2Rx;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            type StepActuatorMutexStrategy = types::StepActuatorMuxtexStrategy;
            type StepActuator = device::StepActuator;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-ps-on")] {
            type PSOnMutexStrategy = types::PSOnMutexStrategy;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-eeprom")] {
            /// The AT24C16 of the board (U4) on I2C1
            type EepromMutexStrategy = types::EepromMutexStrategy;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-probe")] {
            type ProbePwm = types::ProbePwmMutexStrategy;
            type ProbePwmChannel = hwa::HwiResource<device::PwmProbeChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-hot-end")] {
            type HotEndAdc = types::HotEndAdcMutexStrategy;
            type HotEndAdcPin = hwa::HwiResource<device::HotEndAdcPin>;
            type HotEndPwm = types::HotEndPwmMutexStrategy;
            type HotEndPwmChannel = hwa::HwiResource<device::HotEndPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-hot-bed")] {
            type HotBedAdc = types::HotBedAdcMutexStrategy;
            type HotBedAdcPin = hwa::HwiResource<device::HotBedAdcPin>;
            type HotBedPwm = types::HotBedPwmMutexStrategy;
            type HotBedPwmChannel = hwa::HwiResource<device::HotBedPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-fan-layer")] {
            type FanLayerPwm = types::FanLayerPwmMutexStrategy;
            type FanLayerPwmChannel = hwa::HwiResource<device::FanLayerPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-laser-or-spindle")] {
            type LaserPwm = types::LaserPwmMutexStrategy;
            type LaserPwmChannel = hwa::HwiResource<device::PwmLaserChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-coolant")] {
            type CoolantPwm = types::CoolantPwmMutexStrategy;
            type CoolantPwmChannel = hwa::HwiResource<device::CoolantPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-fan-extra-1")] {
            type FanExtra1Pwm = types::FanExtra1PwmMutexStrategy;
            type FanExtra1PwmChannel = hwa::HwiResource<device::FanExtra1PwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-sd-card")] {
            #[const_env::env_item("SD_CARD_MAX_FILES")]
            const SD_CARD_MAX_FILES: usize = 4;
            #[const_env::env_item("SD_CARD_MAX_DIRS")]
            const SD_CARD_MAX_DIRS: usize = 4;
            type SDCardBlockDevice = types::SDCardBlockDevice;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-print-job")] {
            type PrinterControllerSignalMutexType = types::PrinterControllerSignalMutexType;
        }
    }

    //#endregion

    fn init_heap() {
        hwa::info!(
            "Initializing heap ({}) bytes",
            Contract::MAX_HEAP_SIZE_BYTES
        );
        use core::mem::MaybeUninit;
        #[unsafe(link_section = ".bss")]
        static mut HEAP_MEM: [MaybeUninit<u8>; Contract::MAX_HEAP_SIZE_BYTES] =
            [MaybeUninit::uninit(); Contract::MAX_HEAP_SIZE_BYTES];
        unsafe {
            #[allow(static_mut_refs)]
            HEAP.init(HEAP_MEM.as_ptr() as usize, Contract::MAX_HEAP_SIZE_BYTES)
        }
    }

    async fn init(_spawner: embassy_executor::Spawner) -> hwa::HwiContext<Self> {

        //#region "Bootloader reset"

        // The MKS bootloader leaves the PLL running (72 MHz) and the SysTick on: back to the
        // reset state (HSI, PLL off, SysTick off) before embassy sets the clocks up. VTOR is set by
        // cortex-m-rt (`set-vtor`) to the vector table as linked (0x08007000)
        #[cfg(not(feature = "without-bootloader"))]
        {
            unsafe {
                let p = cortex_m::Peripherals::steal();
                let mut syst = p.SYST;
                syst.disable_counter();
                syst.disable_interrupt();
            }
            let rcc = embassy_stm32::pac::RCC;
            rcc.cr().modify(|w| w.set_hsion(true));
            while !rcc.cr().read().hsirdy() {}
            rcc.cfgr().modify(|w| w.set_sw(embassy_stm32::pac::rcc::vals::Sw::HSI));
            while rcc.cfgr().read().sws() != embassy_stm32::pac::rcc::vals::Sw::HSI {}
            rcc.cr().modify(|w| w.set_pllon(false));
            while rcc.cr().read().pllrdy() {}
        }

        //#endregion

        //#region "RCC setup"

        // As Marlin (its MARLIN_F103Vx variant) and Klipper (STM32F103, 8 MHz crystal): the 8 MHz
        // crystal (HSE, oscillator: not bypass), PLL x9: 72 MHz, the maximum of the STM32F103. AHB
        // 72 MHz, APB1 36 MHz (its maximum), APB2 72 MHz and the ADC at 12 MHz as Marlin (Klipper:
        // APB2 36 MHz, ADC 4.5 MHz). Embassy sets the flash to 2 wait states with the prefetch buffer
        let mut config = embassy_stm32::Config::default();
        // The HSI stays on, as both leave it (the flash is only erased and programmed with it on)
        config.rcc.hsi = true;
        config.rcc.hse = Some(embassy_stm32::rcc::Hse {
            freq: embassy_stm32::time::Hertz(8_000_000),
            mode: embassy_stm32::rcc::HseMode::Oscillator,
        });
        config.rcc.pll = Some(embassy_stm32::rcc::Pll {
            src: embassy_stm32::rcc::PllSource::HSE,
            prediv: embassy_stm32::rcc::PllPreDiv::DIV1,
            mul: embassy_stm32::rcc::PllMul::MUL9,
        });
        config.rcc.sys = embassy_stm32::rcc::Sysclk::PLL1_P;
        config.rcc.ahb_pre = embassy_stm32::rcc::AHBPrescaler::DIV1;
        config.rcc.apb1_pre = embassy_stm32::rcc::APBPrescaler::DIV2;
        config.rcc.apb2_pre = embassy_stm32::rcc::APBPrescaler::DIV1;
        config.rcc.adc_pre = embassy_stm32::rcc::ADCPrescaler::DIV6;
        // JTAG off, SWD on: PA15 (X end-stop), PB3 (E0 enable) and PB4 (Z direction) are JTAG pins
        // after the reset
        config.swj = embassy_stm32::gpio::SwjCfg::SwdOnly;

        let p = embassy_stm32::init(config);

        //#endregion

        //#region "with-serial-usb or with-serial-port-1"

        // USART3 (PB10: TX, PB11: RX): the CH340 behind the USB port of the board. As the USB port
        // (`with-serial-usb`) or as the serial port 1: one or the other
        cfg_if::cfg_if! {
            if #[cfg(any(feature = "with-serial-usb", feature = "with-serial-port-1"))] {

                embassy_stm32::bind_interrupts!(struct SerialPort1IRQs {
                    USART3 => embassy_stm32::usart::InterruptHandler<embassy_stm32::peripherals::USART3>;
                    DMA1_CHANNEL2 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH2>;
                    DMA1_CHANNEL3 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH3>;
                });

                let mut cfg = embassy_stm32::usart::Config::default();
                #[cfg(feature = "with-serial-usb")]
                let baud_rate = SERIAL_USB_BAUD_RATE;
                #[cfg(not(feature = "with-serial-usb"))]
                let baud_rate = Self::SERIAL_PORT1_BAUD_RATE;
                cfg.baudrate = baud_rate;
                cfg.data_bits = embassy_stm32::usart::DataBits::DataBits8;
                cfg.stop_bits = embassy_stm32::usart::StopBits::STOP1;
                cfg.parity = embassy_stm32::usart::Parity::ParityNone;
                cfg.detect_previous_overrun = true;

                // UNAVOIDABLE-PANIC: the UART is configured from build constants (baud rate, 8N1) on the
                // fixed clock of the board: it fails at every boot or never (a baud rate that clock cannot
                // produce). The port is part of the board's types: there is no board without it to go on with
                let (usb_port_tx_device, usb_port_rx_device) = embassy_stm32::usart::Uart::new(
                    p.USART3, p.PB11, p.PB10,
                    p.DMA1_CH2, p.DMA1_CH3, SerialPort1IRQs,
                    cfg,
                ).expect("Ready").split();
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-serial-usb")] {
                let serial_usb_tx = hwa::make_static_async_controller!(
                    "SerialUsbTx",
                    types::SerialUsbTxMutexStrategy,
                    device::SerialUsbTx::new(usb_port_tx_device)
                );
                let serial_usb_rx_stream = device::SerialUsbRx::new(usb_port_rx_device);
            }
            else if #[cfg(feature = "with-serial-port-1")] {
                let serial_port_1_tx = hwa::make_static_async_controller!(
                    "SerialPort1Tx",
                    types::SerialPort1TxMutexStrategy,
                    hwa::SerialTxWrapper::new(usb_port_tx_device, baud_rate)
                );
                let serial_port_1_rx_stream = device::SerialPort1Rx::new(usb_port_rx_device);
            }
        }

        //#endregion

        //#region "with-serial-port-2"

        // USART1 (PA9: TX, PA10: RX): the WiFi module header
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-serial-port-2")] {

                embassy_stm32::bind_interrupts!(struct SerialPort2IRQs {
                    USART1 => embassy_stm32::usart::InterruptHandler<embassy_stm32::peripherals::USART1>;
                    DMA1_CHANNEL4 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH4>;
                    DMA1_CHANNEL5 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH5>;
                });

                let mut cfg = embassy_stm32::usart::Config::default();
                cfg.baudrate = Self::SERIAL_PORT2_BAUD_RATE;
                cfg.data_bits = embassy_stm32::usart::DataBits::DataBits8;
                cfg.stop_bits = embassy_stm32::usart::StopBits::STOP1;
                cfg.parity = embassy_stm32::usart::Parity::ParityNone;
                cfg.detect_previous_overrun = true;

                // UNAVOIDABLE-PANIC: the UART is configured from build constants (baud rate, 8N1) on the
                // fixed clock of the board: it fails at every boot or never (a baud rate that clock cannot
                // produce). The port is part of the board's types: there is no board without it to go on with
                let (serial_port_2_tx_device, serial_port_2_rx_device) = embassy_stm32::usart::Uart::new(
                    p.USART1, p.PA10, p.PA9,
                    p.DMA1_CH4, p.DMA1_CH5, SerialPort2IRQs,
                    cfg,
                ).expect("Ready").split();
                let serial_port_2_tx = hwa::make_static_async_controller!(
                    "SerialPort2Tx",
                    types::SerialPort2TxMutexStrategy,
                    hwa::SerialTxWrapper::new(serial_port_2_tx_device, Self::SERIAL_PORT2_BAUD_RATE)
                );
                let serial_port_2_rx_stream = device::SerialPort2Rx::new(serial_port_2_rx_device);
            }
        }

        //#endregion

        //#region "with-sd-card"

        // SDIO: CK PC12, CMD PD2, D0-D3 PC8-PC11 (the micro SD slot of the board): see `io::sd_card`
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-sd-card")] {
                let sd_card_block_device = io::sd_card::SdioCard::new(
                    p.SDIO,
                    (p.PC8, p.PC9, p.PC10, p.PC11, p.PC12, p.PD2),
                    SDIO_FREQUENCY,
                );
            }
        }

        //#endregion

        //#region "with-eeprom"

        // The AT24C16 of the board (U4, 2 KB) on I2C1: PB6 SCL, PB7 SDA, with the 4.7K pull-ups of
        // the board (R17, R18: the F1 has no internal pull-ups on them). At 100 kHz, what the
        // AT24C16N-xx-2.7 guarantees at 3.3V (as Marlin). PB7 is also the FSMC NADV of the display:
        // no conflict, the FSMC is never clocked (printhor does not drive the display)
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-eeprom")] {
                embassy_stm32::bind_interrupts!(struct EepromIrqs {
                    I2C1_EV => embassy_stm32::i2c::EventInterruptHandler<embassy_stm32::peripherals::I2C1>;
                    I2C1_ER => embassy_stm32::i2c::ErrorInterruptHandler<embassy_stm32::peripherals::I2C1>;
                    DMA1_CHANNEL6 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH6>;
                    DMA1_CHANNEL7 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH7>;
                });
                let eeprom = {
                    let mut cfg = embassy_stm32::i2c::Config::default();
                    cfg.frequency = embassy_stm32::time::khz(100);
                    let i2c = device::EepromI2c::new(
                        p.I2C1, p.PB6, p.PB7, p.DMA1_CH6, p.DMA1_CH7, EepromIrqs, cfg,
                    );
                    hwa::make_static_async_controller!(
                        "Eeprom",
                        types::EepromMutexStrategy,
                        device::Eeprom::new(i2c, hwa::eeprom::DEFAULT_I2C_24CXX_ADDRESS)
                    )
                };
            }
        }

        //#endregion

        //#region "with-trinamic"

        // TMC2208 / TMC2209 in UART mode: the sockets of the V1.2 have no UART line, so the
        // PDN_UART pin of each driver is wired to the WiFi header (one wire per driver, every driver
        // at address 0: MS1 and MS2 low, no jumpers), as the Two Trees Sapphire Pro (its Klipper
        // configuration, `uart_pin`). A single-wire software UART, as on the V3.1:
        //
        // | Driver | Pin  | WiFi header                                   |
        // |--------|------|-----------------------------------------------|
        // | X      | PA10 | RX (USART1: not the serial port 2 with it)    |
        // | Y      | PA9  | TX (USART1)                                   |
        // | Z      | PC7  | WIFI_IO1                                      |
        // | E0     | PC13 | WIFI_IO0                                      |
        //
        // PC13 sinks 3 mA at most (it is in the backup domain), and switches slowly: enough for a
        // 9600 baud UART, whose line idles high
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-trinamic")] {
                let trinamic_uart = device::TrinamicUart::new(
                    Self::TRINAMIC_UART_BAUD_RATE,
                    #[cfg(feature = "with-x-axis")]
                    comm::trinamic::AnyPinWrapper(embassy_stm32::gpio::Flex::new(p.PA10)),
                    #[cfg(feature = "with-y-axis")]
                    comm::trinamic::AnyPinWrapper(embassy_stm32::gpio::Flex::new(p.PA9)),
                    #[cfg(feature = "with-z-axis")]
                    comm::trinamic::AnyPinWrapper(embassy_stm32::gpio::Flex::new(p.PC7)),
                    #[cfg(feature = "with-e-axis")]
                    comm::trinamic::AnyPinWrapper(embassy_stm32::gpio::Flex::new(p.PC13)),
                );
            }
        }

        //#endregion

        //#region "with-motion"

        // Driver sockets of the MKS Robin Nano V1.2 (as Marlin's pins_MKS_ROBIN_NANO_common.h). E1 is
        // not supported yet
        //
        // | Socket | STEP | DIR  | EN   | End-stop          |
        // |--------|------|------|------|-------------------|
        // | X      | PE3  | PE2  | PE4  | PA15              |
        // | Y      | PE0  | PB9  | PE1  | PA12              |
        // | Z      | PB5  | PB4  | PB8  | PA11 (Z-)         |
        // | E0     | PD6  | PD3  | PB3  | PC4 (Z+)          |
        // | E1     | PA6  | PA1  | PA3  | -                 |
        //
        // The end-stops X, Y and Z- with the pull-up of the input: the X and Y switches pull the
        // line low when triggered (`X_ENDSTOP_INVERTED`, `Y_ENDSTOP_INVERTED`), and the BLTouch on
        // Z- has an open-drain output, which only pulls it one way (Klipper's `^PA11`)
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-motion")] {

                let motion_pins = device::StepActuator {
                    #[cfg(feature = "with-x-axis")]
                    x_enable_pin: embassy_stm32::gpio::Output::new(p.PE4, embassy_stm32::gpio::Level::High, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(feature = "with-y-axis")]
                    y_enable_pin: embassy_stm32::gpio::Output::new(p.PE1, embassy_stm32::gpio::Level::High, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(feature = "with-z-axis")]
                    z_enable_pin: embassy_stm32::gpio::Output::new(p.PB8, embassy_stm32::gpio::Level::High, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(feature = "with-e-axis")]
                    e_enable_pin: embassy_stm32::gpio::Output::new(p.PB3, embassy_stm32::gpio::Level::High, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(all(feature = "with-endstops", feature = "with-x-axis"))]
                    x_endstop_pin: embassy_stm32::gpio::Input::new(p.PA15, embassy_stm32::gpio::Pull::Up),
                    #[cfg(all(feature = "with-endstops", feature = "with-y-axis"))]
                    y_endstop_pin: embassy_stm32::gpio::Input::new(p.PA12, embassy_stm32::gpio::Pull::Up),
                    #[cfg(all(feature = "with-endstops", feature = "with-z-axis"))]
                    z_endstop_pin: embassy_stm32::gpio::Input::new(p.PA11, embassy_stm32::gpio::Pull::Up),
                    #[cfg(all(feature = "with-endstops", feature = "with-e-axis"))]
                    e_endstop_pin: embassy_stm32::gpio::Input::new(p.PC4, embassy_stm32::gpio::Pull::Down),
                    #[cfg(feature = "with-x-axis")]
                    x_step_pin: embassy_stm32::gpio::Output::new(p.PE3, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(feature = "with-y-axis")]
                    y_step_pin: embassy_stm32::gpio::Output::new(p.PE0, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(feature = "with-z-axis")]
                    z_step_pin: embassy_stm32::gpio::Output::new(p.PB5, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(feature = "with-e-axis")]
                    e_step_pin: embassy_stm32::gpio::Output::new(p.PD6, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(feature = "with-x-axis")]
                    x_dir_pin: embassy_stm32::gpio::Output::new(p.PE2, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(feature = "with-y-axis")]
                    y_dir_pin: embassy_stm32::gpio::Output::new(p.PB9, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(feature = "with-z-axis")]
                    z_dir_pin: embassy_stm32::gpio::Output::new(p.PB4, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(feature = "with-e-axis")]
                    e_dir_pin: embassy_stm32::gpio::Output::new(p.PD3, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                };
            }
        }

        //#endregion

        //#region "The display"

        // The touch screen (FSMC) is not driven by printhor: held in reset (PC6, TFT_RESET) with its
        // backlight off (PD13, TFT_BACKLIGHT), as Klipper's `static_digital_output` of the Sapphire
        // Pro. Not dropped: a dropped pin goes back to an input, and the screen would light up
        core::mem::forget(embassy_stm32::gpio::Output::new(p.PC6, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::Low));
        core::mem::forget(embassy_stm32::gpio::Output::new(p.PD13, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::Low));

        //#endregion

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-ps-on")] {
                let ps_on = hwa::make_static_sync_controller!(
                    "PSOn",
                    types::PSOnMutexStrategy,
                    device::PsOnPin::new(p.PB2, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::Low)
                );
            }
        }

        //#region "Heaters, fans and thermistors"

        // The timer pins as wired on the board: no AFIO remap (`AfioRemap<0>`) of TIM1 and TIM3
        // MKS Robin Nano V1.2: HEATER1 PC3 (no timer: software PWM), HOT BED PA0 (TIM5_CH1), FAN
        // PB1 (TIM3_CH4), HEATER2 PB0 (TIM3_CH3), TH1 PC1 and TB1 PC0 (ADC1).
        // Low frequency PWM: it is fine for the heater MOSFETs (low switching losses) and fans.
        cfg_if::cfg_if!{
            if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed"))] {
                use embassy_stm32::adc::AdcChannel;
                let hotend_hotbed_adc = hwa::make_static_async_controller!(
                    "AdcHotendHotbedController",
                    types::HotEndHotBedAdcMutexStrategy,
                    device::HotEndHotBedAdc::new(p.ADC1)
                );
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-hot-end")] {
                let hot_end_adc = hotend_hotbed_adc.clone();
                let hot_end_adc_pin = hwa::HwiResource::new(p.PC1.degrade_adc());
                let hot_end_pwm = hwa::make_static_sync_controller!(
                    "PwmHotEnd",
                    types::HotEndPwmMutexStrategy,
                    device::PwmHotEnd::new(
                        _spawner,
                        embassy_stm32::gpio::Output::new(p.PC3, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::Low),
                        hwa::make_static_ref!("SoftPwmHotEnd", io::soft_pwm::SoftPwmState, io::soft_pwm::SoftPwmState::new()),
                    )
                );
                let hot_end_pwm_channel = hwa::HwiResource::new(());
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-hot-bed")] {
                let hot_bed_adc = hotend_hotbed_adc.clone();
                let hot_bed_adc_pin = hwa::HwiResource::new(p.PC0.degrade_adc());
                let hot_bed_pwm = hwa::make_static_sync_controller!(
                    "PwmHotBed",
                    types::HotBedPwmMutexStrategy,
                    device::PwmHotBed::new(
                        p.TIM5,
                        Some(embassy_stm32::timer::simple_pwm::PwmPin::new(p.PA0, embassy_stm32::gpio::OutputType::PushPull)),
                        None, None, None,
                        embassy_stm32::time::hz(100),
                        embassy_stm32::timer::low_level::CountingMode::EdgeAlignedUp,
                    )
                );
                let hot_bed_pwm_channel = hwa::HwiResource::new(embassy_stm32::timer::Channel::Ch1);
            }
        }

        // TIM3, as Marlin with a single hot-end: FAN (PB1, CH4) the layer fan (FAN0), HEATER2 (PB0,
        // CH3) the extra fan (FAN1) or the coolant pump or valve (M7/M8 full on)
        cfg_if::cfg_if! {
            if #[cfg(any(feature = "with-fan-layer", feature = "with-coolant", feature = "with-fan-extra-1"))] {
                let pwm_tim3 = hwa::make_static_sync_controller!(
                    "PwmTim3",
                    types::Tim3PwmMutexStrategy,
                    device::PwmTim3::new(
                        p.TIM3,
                        None,
                        None,
                        {
                            #[cfg(any(feature = "with-coolant", feature = "with-fan-extra-1"))]
                            { Some(embassy_stm32::timer::simple_pwm::PwmPin::<'static, _, _, embassy_stm32::gpio::AfioRemap<0>>::new(p.PB0, embassy_stm32::gpio::OutputType::PushPull)) }
                            #[cfg(not(any(feature = "with-coolant", feature = "with-fan-extra-1")))]
                            { None }
                        },
                        {
                            #[cfg(feature = "with-fan-layer")]
                            { Some(embassy_stm32::timer::simple_pwm::PwmPin::<'static, _, _, embassy_stm32::gpio::AfioRemap<0>>::new(p.PB1, embassy_stm32::gpio::OutputType::PushPull)) }
                            #[cfg(not(feature = "with-fan-layer"))]
                            { None }
                        },
                        embassy_stm32::time::hz(100),
                        embassy_stm32::timer::low_level::CountingMode::EdgeAlignedUp,
                    )
                );
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-fan-layer")] {
                let fan_layer_pwm = pwm_tim3.clone();
                let fan_layer_pwm_channel = hwa::HwiResource::new(embassy_stm32::timer::Channel::Ch4);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-coolant")] {
                let coolant_pwm = pwm_tim3.clone();
                let coolant_pwm_channel = hwa::HwiResource::new(embassy_stm32::timer::Channel::Ch3);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-fan-extra-1")] {
                let fan_extra1_pwm = pwm_tim3.clone();
                let fan_extra1_pwm_channel = hwa::HwiResource::new(embassy_stm32::timer::Channel::Ch3);
            }
        }

        //#endregion

        //#region "Laser (TIM1)"

        // The TTL input of a laser module, on the BLTouch / servo header: PA8 (TIM1_CH1), 3.3 V
        // logic, 5 kHz (as the Nucleo CNC hat). The header of the probe: one or the other (see
        // `device::PwmProbe`). Switched by the step executor along the motion (M3/M4 power, off on
        // the rapids): a critical section mutex (see `types::LaserMutexType`)
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-laser-or-spindle")] {
                let laser_pwm = hwa::make_static_sync_controller!(
                    "PwmLaser",
                    types::LaserPwmMutexStrategy,
                    device::PwmLaser::new(
                        p.TIM1,
                        Some(embassy_stm32::timer::simple_pwm::PwmPin::<'static, _, _, embassy_stm32::gpio::AfioRemap<0>>::new(p.PA8, embassy_stm32::gpio::OutputType::PushPull)),
                        None,
                        None,
                        None,
                        embassy_stm32::time::hz(5_000),
                        embassy_stm32::timer::low_level::CountingMode::EdgeAlignedUp,
                    )
                );
                let laser_pwm_channel = hwa::HwiResource::new(embassy_stm32::timer::Channel::Ch1);
            }
        }

        //#endregion

        //#region "Probe (TIM1)"

        // The BLTouch servo on the BLTouch / servo header: PA8 (TIM1_CH1), 50 Hz. The probe
        // triggers the Z- end-stop (PA11)
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-probe")] {
                let probe_pwm = hwa::make_static_sync_controller!(
                    "PwmProbe",
                    types::ProbePwmMutexStrategy,
                    device::PwmProbe::new(
                        p.TIM1,
                        Some(embassy_stm32::timer::simple_pwm::PwmPin::<'static, _, _, embassy_stm32::gpio::AfioRemap<0>>::new(p.PA8, embassy_stm32::gpio::OutputType::PushPull)),
                        None,
                        None,
                        None,
                        embassy_stm32::time::hz(50),
                        embassy_stm32::timer::low_level::CountingMode::EdgeAlignedUp,
                    )
                );
                let probe_pwm_channel = hwa::HwiResource::new(embassy_stm32::timer::Channel::Ch1);
            }
        }

        //#endregion

        hwa::HwiContext {
            sys_watch_dog: hwa::make_static_async_controller!(
                "WatchDogController",
                types::WatchDogMutexStrategy,
                device::Watchdog::new(p.IWDG, Self::WATCHDOG_TIMEOUT_US)
            ),
            #[cfg(feature = "with-serial-usb")]
            serial_usb_tx,
            #[cfg(feature = "with-serial-usb")]
            serial_usb_rx_stream,
            #[cfg(feature = "with-serial-port-1")]
            serial_port_1_tx,
            #[cfg(feature = "with-serial-port-1")]
            serial_port_1_rx_stream,
            #[cfg(feature = "with-serial-port-2")]
            serial_port_2_tx,
            #[cfg(feature = "with-serial-port-2")]
            serial_port_2_rx_stream,
            #[cfg(feature = "with-sd-card")]
            sd_card_block_device,
            #[cfg(feature = "with-eeprom")]
            eeprom,
            #[cfg(feature = "with-ps-on")]
            ps_on,
            #[cfg(feature = "with-motion")]
            motion_pins,
            #[cfg(feature = "with-trinamic")]
            trinamic_uart,
            #[cfg(feature = "with-probe")]
            probe_pwm,
            #[cfg(feature = "with-probe")]
            probe_pwm_channel,
            #[cfg(feature = "with-laser-or-spindle")]
            laser_pwm,
            #[cfg(feature = "with-laser-or-spindle")]
            laser_pwm_channel,
            #[cfg(feature = "with-fan-layer")]
            fan_layer_pwm,
            #[cfg(feature = "with-fan-layer")]
            fan_layer_pwm_channel,
            #[cfg(feature = "with-coolant")]
            coolant_pwm,
            #[cfg(feature = "with-coolant")]
            coolant_pwm_channel,
            #[cfg(feature = "with-fan-extra-1")]
            fan_extra1_pwm,
            #[cfg(feature = "with-fan-extra-1")]
            fan_extra1_pwm_channel,
            #[cfg(feature = "with-hot-end")]
            hot_end_adc,
            #[cfg(feature = "with-hot-end")]
            hot_end_adc_pin,
            #[cfg(feature = "with-hot-end")]
            hot_end_pwm,
            #[cfg(feature = "with-hot-end")]
            hot_end_pwm_channel,
            #[cfg(feature = "with-hot-bed")]
            hot_bed_adc,
            #[cfg(feature = "with-hot-bed")]
            hot_bed_adc_pin,
            #[cfg(feature = "with-hot-bed")]
            hot_bed_pwm,
            #[cfg(feature = "with-hot-bed")]
            hot_bed_pwm_channel,
        }
    }

    fn sys_reset() {
        cortex_m::peripheral::SCB::sys_reset();
    }

    fn sys_stop() {
        // Not needed
    }

    // Execute closure f in an interrupt-free context.
    // In native this is not required, so does nothing
    fn interrupt_free<F, R>(f: F) -> R
    where
        F: FnOnce() -> R,
    {
        f()
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {

            fn setup_ticker() {
                unsafe {
                    let mut p = cortex_m::Peripherals::steal();
                    let mut syst = p.SYST;
                    syst.set_clock_source(cortex_m::peripheral::syst::SystClkSource::Core);
                    let reload: u32 = ((Contract::PROCESSOR_SYS_CK_MHZ / Contract::STEP_PLANNER_CLOCK_FREQUENCY) - 1).max(1);
                    hwa::info!(
                        "SYST reload set to {} ({} Hz)",
                        reload,
                        Contract::STEP_PLANNER_CLOCK_FREQUENCY
                    );
                    syst.set_reload(reload);
                    syst.clear_current();
                    p.SCB.set_priority(cortex_m::peripheral::scb::SystemHandler::SysTick, 2);
                }
            }

            fn pause_ticker() {
                unsafe {
                    let p = cortex_m::Peripherals::steal();
                    let mut syst = p.SYST;
                    syst.disable_counter();
                    syst.disable_interrupt();
                }
                hwa::info!("Ticker Paused");
            }

            fn resume_ticker() {
                hwa::debug!("Ticker Resumed");
                unsafe {
                    let p = cortex_m::Peripherals::steal();
                    let mut syst = p.SYST;
                    syst.enable_counter();
                    syst.enable_interrupt();
                }
                hwa::info!("Ticker Resumed");
            }
        }
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-motion")] {
        unsafe extern "Rust" {
            fn do_tick();
        }

        use cortex_m_rt::exception;
        #[exception]
        fn SysTick() {
            #[cfg(feature = "with-motion")]
            unsafe {
                do_tick();
            }
        }
    }
}
