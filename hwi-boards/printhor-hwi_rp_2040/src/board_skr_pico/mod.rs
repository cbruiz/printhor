//! Hardware Interface implementation for the BigTreeTech SKR Pico V1.0 (RP2040)
//!
//! Pinout (BTT SKR Pico V1.0 schematic, as Klipper's `generic-bigtreetech-skr-pico-v1.0.cfg` and
//! Marlin's `pins_BTT_SKR_PICO.h`):
//!
//! | Function            | X      | Y      | Z                  | E0             |
//! |---------------------|--------|--------|--------------------|----------------|
//! | STEP                | GPIO11 | GPIO6  | GPIO19             | GPIO14         |
//! | DIR                 | GPIO10 | GPIO5  | GPIO28             | GPIO13         |
//! | EN (active low)     | GPIO12 | GPIO7  | GPIO2              | GPIO15         |
//! | End-stop            | GPIO4  | GPIO3  | GPIO25 (or GPIO22) | GPIO16         |
//! | TMC2209 UART addr.  | 0      | 2      | 1                  | 3              |
//!
//! * TMC2209 single-wire UART: UART1, TX GPIO8 (through 1K), RX GPIO9.
//! * Heaters: HE GPIO23 (PWM 3B), HB GPIO21 (PWM 2B). Thermistors: TH0 GPIO27 (ADC1), THB GPIO26
//!   (ADC0), 4.7K pull-up to 3.3V.
//! * Fans: FAN1 GPIO17 (PWM 0B, layer fan), FAN2 GPIO18 (PWM 1A, extra fan 1), FAN3 GPIO20 (not
//!   driven: it shares the PWM slice of the bed).
//! * Probe header (BLTouch): servo GPIO29 (PWM 6B), signal GPIO22.
//! * Raspberry Pi header: UART0, TX GPIO0, RX GPIO1 (serial port 1). RGB (WS2812): GPIO24 (unused).
//!
//! The board has no SD card, EEPROM, PS-ON nor debug probe: it is flashed through USB (BOOTSEL)
//! and keeps its settings in the flash (see README.md).

use printhor_hwa_common as hwa;
use hwa::HwiContract;

mod device;
mod types;

pub(crate) mod io;

#[cfg(feature = "with-serial-port-2")]
compile_error!("The SKR Pico has a single free UART (serial port 1, on the Raspberry Pi header)");
// No PS-ON connector: PS-ON goes to the RGB header (GPIO24), the only free signal with 5 V and GND
// next to it. The laser output takes it too: one or the other
#[cfg(all(feature = "with-ps-on", feature = "with-laser-or-spindle"))]
compile_error!("SKR Pico: PS-ON and the laser share the RGB header (GPIO24): enable one of `with-ps-on` or `with-laser-or-spindle`");
#[cfg(any(feature = "with-sd-card", feature = "with-spi"))]
compile_error!("The SKR Pico has no SD card (nor SPI header)");
#[cfg(feature = "with-i2c")]
compile_error!("The SKR Pico has no I2C header");
#[cfg(any(feature = "with-motion-delta-kinematics", feature = "with-motion-anthropomorphic-kinematics"))]
compile_error!("Kinematics not supported on the SKR Pico (cartesian and Core-XY only)");

#[global_allocator]
static HEAP: embedded_alloc::LlffHeap = embedded_alloc::LlffHeap::empty();

/// Whether the Z end-stop is the signal of the probe header (GPIO22: BLTouch, as Marlin's
/// `USE_PROBE_FOR_Z_HOMING`) instead of the Z-STOP connector (GPIO25). By default, the probe when
/// there is one (`with-probe`). Overridable at build time
#[cfg(all(feature = "with-motion", feature = "with-z-axis"))]
#[const_env::env_item("Z_ENDSTOP_ON_PROBE_PORT")]
const Z_ENDSTOP_ON_PROBE_PORT: bool = cfg!(feature = "with-probe");

/// PWM frequency of the heaters, the fans and the coolant (a slice is shared by the bed and FAN3)
#[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-fan-layer", feature = "with-fan-extra-1", feature = "with-coolant"))]
const POWER_PWM_FREQUENCY_HZ: u32 = 100;

/// PWM frequency of the servo signal (BLTouch): 20 ms period
#[cfg(feature = "with-probe")]
const SERVO_PWM_FREQUENCY_HZ: u32 = 50;

/// PWM frequency of the laser TTL input (as the MKS Robin Nano, the SKR Mini E3 and the Nucleo CNC
/// hat)
#[cfg(feature = "with-laser-or-spindle")]
const LASER_PWM_FREQUENCY_HZ: u32 = 5_000;

/// The channel of the M117 messages (the display): `serial-usb`, `serial-port-1`, `serial-port-2` or
/// `internal` (no port). Overridable at build time with the `DISPLAY_CHANNEL` environment variable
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
    const MACHINE_TYPE: &'static str = "SKR Pico";
    const MACHINE_BOARD: &'static str = "SKR_PICO_V1";

    /// None: this board inverts the DIR signals by itself, from the same `INVERT_X_DIR`...
    /// variables (see `device.rs`: the extruder is inverted by default there)
    #[cfg(feature = "with-motion")]
    const STEPPER_DIR_INVERTED: hwa::CoordSel = hwa::CoordSel::empty();
    /// Dual ARM Cortex M0+ @133MHz, 264kB SRAM, 2MB QSPI flash
    const MACHINE_PROCESSOR: &'static str = "RP2040";

    /// 133 MHz: the highest system clock at the nominal core voltage (1.10V). The PLL is set to it
    /// at start-up (embassy-rp would run at 125 MHz otherwise)
    const PROCESSOR_SYS_CK_MHZ: u32 = 133_000_000;

    //#endregion

    //#region "Watchdog settings"

    /// At most ~8.3 s on the RP2040
    #[const_env::env_item("WATCHDOG_TIMEOUT_US")]
    const WATCHDOG_TIMEOUT_US: u32 = 8_000_000;

    //#endregion

    //#region "Memory management/tracking settings"

    #[const_env::env_item("MAX_HEAP_SIZE_BYTES")]
    const MAX_HEAP_SIZE_BYTES: usize = 1024;

    /// With `with-motion-core`, the 32 KB stack of core 1 is a static allocation too
    #[const_env::env_item("MAX_EXPECTED_STATIC_ALLOC_BYTES")]
    const MAX_EXPECTED_STATIC_ALLOC_BYTES: usize = match cfg!(feature = "with-motion-core") {
        true => 65536,
        false => 32768,
    };

    fn heap_current_size() -> usize {
        HEAP.used()
    }

    //#endregion

    //#region "Feature [with-motion] settings"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            cfg_if::cfg_if! {
                if #[cfg(feature = "with-motion-core-xy-kinematics")] {
                    // A Voron V0.2 (the reference machine of this board): 120 mm cube, 2GT-20T
                    // pulleys (X/Y 5 full steps/mm), Z lead screw of 2 mm (100 full steps/mm)
                    // and a geared extruder (~44 full steps/mm)

                    const DEFAULT_WORLD_SIZE_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_WORLD_SIZE_FU", x=220.0, y=220.0, z=220.0)
                    };

                    const DEFAULT_WORLD_CENTER_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_WORLD_CENTER_FU", x=110.0, y=110.0, z=110.0)
                    };

                    /// As Marlin's `HOMING_FEEDRATE_MM_M` (no acceleration ramp)
                    const HOMING_FEED_RATE_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "HOMING_FEED_RATE_PS", x=50.0, y=50.0, z=5.0)
                    };

                    const DEFAULT_MAX_SPEED_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_SPEED_PS", x=500.0, y=500.0, z=100.0, e=300.0)
                    };

                    const DEFAULT_MAX_ACCEL_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_ACCEL_PS", x=5000.0, y=5000.0, z=350.0, e=3000.0)
                    };

                    const DEFAULT_MAX_JERK_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_JERK_PS", x=60000.0, y=60000.0, z=5000.0, e=200000.0)
                    };

                    const DEFAULT_TRAVEL_SPEED_PS: hwa::math::Real = const {
                        hwa::make_real!(env = "DEFAULT_TRAVEL_SPEED_PS", 200.0)
                    };

                    const DEFAULT_UNITS_PER_WU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_UNITS_PER_WU", x=5.0, y=5.0, z=100.0, e=44.1)
                    };

                    const DEFAULT_MICRO_STEPS_PER_AXIS: hwa::math::TVector<u16> = const {
                        hwa::make_vector!(env = "DEFAULT_MICRO_STEPS_PER_AXIS", x=8, y=8, z=8, e=4)
                    };
                }
                else {
                    // Assuming #[cfg(feature = "with-motion-cartessian-kinematics")]
                    // A Creality Ender-3 (the usual target of this board, as Klipper's example):
                    // 235x235x250, 2GT-20T pulleys (X/Y 5 full steps/mm), T8 lead screw (Z 25 full
                    // steps/mm) and the stock extruder (93 steps/mm at 16 micro-steps)

                    const DEFAULT_WORLD_SIZE_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_WORLD_SIZE_FU", x=220.0, y=220.0, z=220.0)
                    };

                    const DEFAULT_WORLD_CENTER_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_WORLD_CENTER_FU", x=110.0, y=110.0, z=110.0)
                    };

                    /// As Marlin's `HOMING_FEEDRATE_MM_M` (no acceleration ramp)
                    const HOMING_FEED_RATE_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "HOMING_FEED_RATE_PS", x=50.0, y=50.0, z=4.0)
                    };

                    /// Z: lead screw, 10 mm/s is 4 kHz (400 steps/mm)
                    const DEFAULT_MAX_SPEED_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_SPEED_PS", x=500.0, y=500.0, z=100.0, e=300.0)
                    };

                    const DEFAULT_MAX_ACCEL_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_ACCEL_PS", x=3000.0, y=3000.0, z=100.0, e=3000.0)
                    };

                    const DEFAULT_MAX_JERK_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_JERK_PS", x=40000.0, y=40000.0, z=2000.0, e=200000.0)
                    };

                    /// The feed rate of the moves before the first `F` (then it is modal)
                    const DEFAULT_TRAVEL_SPEED_PS: hwa::math::Real = const {
                        hwa::make_real!(env = "DEFAULT_TRAVEL_SPEED_PS", 150.0)
                    };

                    /// Full steps per mm (independent of the micro-stepping)
                    const DEFAULT_UNITS_PER_WU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_UNITS_PER_WU", x=5.0, y=5.0, z=25.0, e=5.8125)
                    };

                    const DEFAULT_MICRO_STEPS_PER_AXIS: hwa::math::TVector<u16> = const {
                        hwa::make_vector!(env = "DEFAULT_MICRO_STEPS_PER_AXIS", x=8, y=8, z=8, e=4)
                    };
                }
            }

            /// 200 Hz (5 ms windows), the optimum measured on the board (benchmark 2026-11-27, see
            /// SKR_PICO_perf.md). The step rate ramps linearly inside each window: at 200 Hz the
            /// steps follow the S-curve within the tick quantization up to 100000 mm/s³ (at 100 Hz
            /// they were off by 21 % of a step period with 1250 mm/s² / 40000 mm/s³). Faster
            /// sampling gains nothing for the usual profiles and costs CPU (a window takes
            /// ~0.28 ms): 6-8 % slower dense curves at 250 Hz with input shaping, 11 % at 500 Hz.
            /// The rest (minimum) speed is 2·f / steps per mm: 5 mm/s at 80 steps/mm
            #[const_env::env_item("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY")]
            const MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY: u32 = 200;

            /// One step (pin toggle, `dedge`) per tick at most: 50 kHz / 80 steps/mm = 625 mm/s
            /// per motor. The ticker costs ~2.2 µs per tick (11 % of the CPU idle, 16 % at
            /// 300 mm/s), and every tick is taken from the work per move, which bounds the dense
            /// curves: 50 kHz is the knee (SKR_PICO_perf.md). 62.5 kHz runs them 6 % slower,
            /// 100 kHz 15 %, 200 kHz twice slower; 40 kHz is no faster
            #[const_env::env_item("STEP_PLANNER_CLOCK_FREQUENCY")]
            const STEP_PLANNER_CLOCK_FREQUENCY: u32 = 50_000;

            #[const_env::env_item("SEGMENT_QUEUE_SIZE")]
            const SEGMENT_QUEUE_SIZE: u8 = 40;

            /// Step plans (windows) queued ahead of the ticker: 24 windows are 120 ms at 200 Hz, four
            /// times the longest planner run measured (31 ms)
            #[const_env::env_item("U_SEGMENT_QUEUE_SIZE")]
            const U_SEGMENT_QUEUE_SIZE: u8 = 24;
        }
    }

    //#endregion

    //#region Constant settings for with-hot-end feature [...]

    cfg_if::cfg_if! {
        if #[cfg(feature="with-hot-end")] {

            // TH0 (GPIO27): 4.7K pull-up to 3.3V, NTC to GND. The conversion is ratiometric
            // (ADC_VREF is the same 3.3V), so the reference is the full scale of the 12 bits ADC
            #[const_env::env_item("HOT_END_ADC_V_REF_DEFAULT_MV")]
            const HOT_END_ADC_V_REF_DEFAULT_MV: u16 = 3300;

            #[const_env::env_item("HOT_END_ADC_V_REF_DEFAULT_SAMPLE")]
            const HOT_END_ADC_V_REF_DEFAULT_SAMPLE: u16 = 4095;

            /// NTC 100K B3950
            #[const_env::env_item("HOT_END_THERM_BETA")]
            const HOT_END_THERM_BETA: f32 = 3950.0;

            #[const_env::env_item("HOT_END_THERM_NOMINAL_RESISTANCE")]
            const HOT_END_THERM_NOMINAL_RESISTANCE: f32 = 100000.0;

            /// The pull-up of TH0 on the board: R25, 4.7 kΩ to ADC_VREF (schematic of the BTT SKR Pico
            /// V1.0; R59 and R26, 2.37 kΩ, in series to GPIO27, C29, 0.1 µF, to ground and a BAV99
            /// clamp). Not the internal pull-up of the MCU: an analog input has none
            #[const_env::env_item("HOT_END_THERM_PULL_UP_RESISTANCE")]
            const HOT_END_THERM_PULL_UP_RESISTANCE: f32 = 4700.0;
        }
    }
    cfg_if::cfg_if! {
        if #[cfg(feature="with-hot-bed")] {

            // THB (GPIO26): 4.7K pull-up to 3.3V, NTC to GND
            #[const_env::env_item("HOT_BED_ADC_V_REF_DEFAULT_MV")]
            const HOT_BED_ADC_V_REF_DEFAULT_MV: u16 = 3300;

            #[const_env::env_item("HOT_BED_ADC_V_REF_DEFAULT_SAMPLE")]
            const HOT_BED_ADC_V_REF_DEFAULT_SAMPLE: u16 = 4095;

            /// NTC 100K B3950
            #[const_env::env_item("HOT_BED_THERM_BETA")]
            const HOT_BED_THERM_BETA: f32 = 3950.0;

            #[const_env::env_item("HOT_BED_THERM_NOMINAL_RESISTANCE")]
            const HOT_BED_THERM_NOMINAL_RESISTANCE: f32 = 100000.0;

            /// The pull-up of THB on the board: R11, 4.7 kΩ to ADC_VREF (schematic of the BTT SKR Pico
            /// V1.0; R58 and R12, 2.37 kΩ, in series to GPIO26, C24, 0.1 µF, to ground)
            #[const_env::env_item("HOT_BED_THERM_PULL_UP_RESISTANCE")]
            const HOT_BED_THERM_PULL_UP_RESISTANCE: f32 = 4700.0;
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

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-print-job")] {
            type PrinterControllerSignalMutexType = types::PrinterControllerSignalMutexType;
        }
    }

    //#endregion

    //#region Locking strategies for shared devices/controllers/adaptors [...]

    type EventBusMutexStrategy = types::EventBusMutexStrategy;

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-serial-usb")] {
            #[const_env::env_item("SERIAL_USB_PACKET_SIZE")]
            const SERIAL_USB_PACKET_SIZE: usize = 64;

            type SerialUsbTx = types::SerialUsbTxMutexStrategy;
            type SerialUsbRx = io::serial_usb::SerialUsbInputStream;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-serial-port-1")] {
            /// The Raspberry Pi header (Klipper's host, OctoPrint...)
            #[const_env::env_item("SERIAL_PORT1_BAUD_RATE")]
            const SERIAL_PORT1_BAUD_RATE: u32 = 115200;
            #[const_env::env_item("SERIAL_PORT1_RX_BUFFER_SIZE")]
            const SERIAL_PORT1_RX_BUFFER_SIZE: usize = 256;

            type SerialPort1Tx = types::SerialPort1TxMutexStrategy;
            type SerialPort1Rx = device::SerialPort1Rx;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            type StepActuatorMutexStrategy = types::StepActuatorMuxtexStrategy;
            type StepActuator = device::StepActuator;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-eeprom")] {
            type EepromMutexStrategy = types::EepromMutexStrategy;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-ps-on")] {
            type PSOnMutexStrategy = types::PSOnMutexStrategy;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-probe")] {
            type ProbePwm = types::ProbePwmMutexStrategy;
            type ProbePwmChannel = hwa::HwiResource<device::PwmProbeChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-laser-or-spindle")] {
            type LaserPwm = types::LaserPwmMutexStrategy;
            type LaserPwmChannel = hwa::HwiResource<device::PwmLaserChannel>;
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
        if #[cfg(feature = "with-fan-extra-1")] {
            type FanExtra1Pwm = types::FanExtra1PwmMutexStrategy;
            type FanExtra1PwmChannel = hwa::HwiResource<device::FanExtra1PwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-coolant")] {
            type CoolantPwm = types::CoolantPwmMutexStrategy;
            type CoolantPwmChannel = hwa::HwiResource<device::CoolantPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-trinamic")] {
            /// The hardware UART1 (Marlin's rate for this board). The drivers detect the rate
            #[const_env::env_item("TRINAMIC_UART_BAUD_RATE")]
            const TRINAMIC_UART_BAUD_RATE: u32 = 115200;
            type TrinamicUartDevice = types::TrinamicUartDevice;

            /// The on-board TMC2209 (0R11), as Marlin's `X_RSENSE`...
            #[const_env::env_item("TRINAMIC_RSENSE_OHMS")]
            const TRINAMIC_RSENSE_OHMS: f32 = 0.11;

            /// mA RMS, as Klipper's example for this board (`run_current`)
            const TRINAMIC_RUN_CURRENT_MA: hwa::math::TVector<u16> = const {
                hwa::make_vector!(env = "TRINAMIC_RUN_CURRENT_MA", x=580, y=580, z=580, e=650)
            };

            /// As Marlin's `HOLD_MULTIPLIER`
            #[const_env::env_item("TRINAMIC_HOLD_MULTIPLIER")]
            const TRINAMIC_HOLD_MULTIPLIER: f32 = 0.5;
        }
    }

    //#endregion

    fn init_heap() {
        hwa::info!("Initializing heap ({}) bytes", Contract::MAX_HEAP_SIZE_BYTES);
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

        //#region "Clocks"

        // UNAVOIDABLE-PANIC: the system clock is a build constant (PROCESSOR_SYS_CK_MHZ): a frequency
        // the PLL cannot make fails at every boot, before anything else runs. Another clock would change
        // every timing of the firmware without notice
        let p = embassy_rp::init(embassy_rp::config::Config::new(
            embassy_rp::clocks::ClockConfig::system_freq(Self::PROCESSOR_SYS_CK_MHZ)
                .expect("A valid system clock"),
        ));
        hwa::info!("System clock: {} Hz", embassy_rp::clocks::clk_sys_freq());

        //#endregion

        //#region "Interrupts"

        embassy_rp::bind_interrupts!(struct BoardIrqs {
            #[cfg(feature = "with-serial-usb")]
            USBCTRL_IRQ => embassy_rp::usb::InterruptHandler<embassy_rp::peripherals::USB>;
            #[cfg(feature = "with-serial-port-1")]
            UART0_IRQ => embassy_rp::uart::BufferedInterruptHandler<embassy_rp::peripherals::UART0>;
            #[cfg(feature = "with-trinamic")]
            UART1_IRQ => embassy_rp::uart::BufferedInterruptHandler<embassy_rp::peripherals::UART1>;
            #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed"))]
            ADC_IRQ_FIFO => embassy_rp::adc::InterruptHandler;
        });

        // Below the step ticker (at the highest level: see setup_ticker), so that it preempts them.
        // With `with-motion-core` (the default of the profiles) the ticker is on core 1 and these
        // interrupts on core 0
        {
            use embassy_rp::interrupt::{InterruptExt, Priority};
            embassy_rp::interrupt::TIMER_IRQ_0.set_priority(Priority::P1);
            embassy_rp::interrupt::USBCTRL_IRQ.set_priority(Priority::P2);
            embassy_rp::interrupt::UART0_IRQ.set_priority(Priority::P2);
            embassy_rp::interrupt::UART1_IRQ.set_priority(Priority::P2);
            embassy_rp::interrupt::ADC_IRQ_FIFO.set_priority(Priority::P2);
        }

        //#endregion

        //#region "with-serial-usb"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-serial-usb")] {
                hwa::info!("Creating USB Driver");
                let mut usb_serial_device = io::serial_usb::SerialUsbDevice::new(
                    embassy_rp::usb::Driver::new(p.USB, BoardIrqs)
                );
                hwa::info!("Spawning USB Driver Task");
                usb_serial_device.spawn(_spawner);

                let (usb_serial_rx_device, sender) = usb_serial_device.split();

                let serial_usb_tx = hwa::make_static_async_controller!(
                    "UsbSerialTxController",
                    types::SerialUsbTxMutexStrategy,
                    sender
                );

                let serial_usb_rx_stream = io::serial_usb::SerialUsbInputStream::new(usb_serial_rx_device);
            }
        }

        //#endregion

        //#region "with-serial-port-1"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-serial-port-1")] {
                let (serial_port_1_tx, serial_port_1_rx_stream) = {
                    let mut cfg = embassy_rp::uart::Config::default();
                    cfg.baudrate = Self::SERIAL_PORT1_BAUD_RATE;
                    cfg.data_bits = embassy_rp::uart::DataBits::DataBits8;
                    cfg.stop_bits = embassy_rp::uart::StopBits::STOP1;
                    cfg.parity = embassy_rp::uart::Parity::ParityNone;

                    type TxBufferType = [u8; 128];
                    type RxBufferType = [u8; <Contract as HwiContract>::SERIAL_PORT1_RX_BUFFER_SIZE];
                    let uart = embassy_rp::uart::BufferedUart::new(
                        p.UART0, p.PIN_0, p.PIN_1, BoardIrqs,
                        hwa::make_static_ref!("SerialPort1TxBuffer", TxBufferType, [0; 128]),
                        hwa::make_static_ref!(
                            "SerialPort1RxBuffer", RxBufferType,
                            [0; <Contract as HwiContract>::SERIAL_PORT1_RX_BUFFER_SIZE]
                        ),
                        cfg,
                    );
                    let (tx, rx) = uart.split();
                    (
                        hwa::make_static_async_controller!(
                            "SerialPort1Tx",
                            types::SerialPort1TxMutexStrategy,
                            hwa::SerialTxWrapper::new(tx, Self::SERIAL_PORT1_BAUD_RATE),
                        ),
                        io::serial_port_1::SerialPort1RxInputStream::new(rx),
                    )
                };
            }
        }

        //#endregion

        //#region "with-trinamic"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-trinamic")] {
                let trinamic_uart = {
                    let mut cfg = embassy_rp::uart::Config::default();
                    cfg.baudrate = Self::TRINAMIC_UART_BAUD_RATE;
                    cfg.data_bits = embassy_rp::uart::DataBits::DataBits8;
                    cfg.stop_bits = embassy_rp::uart::StopBits::STOP1;
                    cfg.parity = embassy_rp::uart::Parity::ParityNone;

                    type TxBufferType = [u8; 32];
                    type RxBufferType = [u8; 64];
                    io::trinamic::TrinamicUartWrapper::new(
                        embassy_rp::uart::BufferedUart::new(
                            p.UART1, p.PIN_8, p.PIN_9, BoardIrqs,
                            hwa::make_static_ref!("TrinamicTxBuffer", TxBufferType, [0; 32]),
                            hwa::make_static_ref!("TrinamicRxBuffer", RxBufferType, [0; 64]),
                            cfg,
                        ),
                        Self::TRINAMIC_UART_BAUD_RATE,
                    )
                };
            }
        }

        //#endregion

        //#region "with-motion"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-motion")] {
                use embassy_rp::gpio::{Input, Level, Output, Pull};

                #[cfg(all(feature = "with-endstops", feature = "with-z-axis"))]
                let z_endstop: embassy_rp::Peri<'static, embassy_rp::gpio::AnyPin> = match Z_ENDSTOP_ON_PROBE_PORT {
                    true => p.PIN_22.into(),
                    false => p.PIN_25.into(),
                };

                let motion_pins = device::StepActuator {
                    #[cfg(feature = "with-x-axis")]
                    x_enable_pin: Output::new(p.PIN_12, Level::High),
                    #[cfg(feature = "with-y-axis")]
                    y_enable_pin: Output::new(p.PIN_7, Level::High),
                    #[cfg(feature = "with-z-axis")]
                    z_enable_pin: Output::new(p.PIN_2, Level::High),
                    #[cfg(feature = "with-e-axis")]
                    e_enable_pin: Output::new(p.PIN_15, Level::High),
                    #[cfg(all(feature = "with-endstops", feature = "with-x-axis"))]
                    x_endstop_pin: Input::new(p.PIN_4, Pull::Up),
                    #[cfg(all(feature = "with-endstops", feature = "with-y-axis"))]
                    y_endstop_pin: Input::new(p.PIN_3, Pull::Up),
                    #[cfg(all(feature = "with-endstops", feature = "with-z-axis"))]
                    z_endstop_pin: Input::new(z_endstop, Pull::Up),
                    #[cfg(all(feature = "with-endstops", feature = "with-e-axis"))]
                    e_endstop_pin: Input::new(p.PIN_16, Pull::Up),
                    #[cfg(feature = "with-x-axis")]
                    x_step_pin: Output::new(p.PIN_11, Level::Low),
                    #[cfg(feature = "with-y-axis")]
                    y_step_pin: Output::new(p.PIN_6, Level::Low),
                    #[cfg(feature = "with-z-axis")]
                    z_step_pin: Output::new(p.PIN_19, Level::Low),
                    #[cfg(feature = "with-e-axis")]
                    e_step_pin: Output::new(p.PIN_14, Level::Low),
                    #[cfg(feature = "with-x-axis")]
                    x_dir_pin: Output::new(p.PIN_10, Level::Low),
                    #[cfg(feature = "with-y-axis")]
                    y_dir_pin: Output::new(p.PIN_5, Level::Low),
                    #[cfg(feature = "with-z-axis")]
                    z_dir_pin: Output::new(p.PIN_28, Level::Low),
                    #[cfg(feature = "with-e-axis")]
                    e_dir_pin: Output::new(p.PIN_13, Level::Low),
                };
            }
        }

        //#endregion

        //#region "with-eeprom"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-eeprom")] {
                let eeprom = hwa::make_static_async_controller!(
                    "Eeprom",
                    types::EepromMutexStrategy,
                    io::eeprom::FlashEeprom::new(embassy_rp::flash::Flash::new_blocking(p.FLASH))
                );
            }
        }

        //#endregion

        //#region "with-ps-on"

        // PS-ON on the RGB header (GPIO24): low (power supply off) until M80
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-ps-on")] {
                let ps_on = hwa::make_static_sync_controller!(
                    "PSOn",
                    types::PSOnMutexStrategy,
                    device::PsOnPin::new(p.PIN_24, embassy_rp::gpio::Level::Low)
                );
            }
        }

        //#endregion

        //#region "with-probe"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-probe")] {
                let probe_pwm = hwa::make_static_sync_controller!(
                    "PwmServo",
                    types::ProbePwmMutexStrategy,
                    device::PwmServo::new(
                        [Some(embassy_rp::pwm::Pwm::new_output_b(
                            p.PWM_SLICE6, p.PIN_29, embassy_rp::pwm::Config::default()
                        ))],
                        SERVO_PWM_FREQUENCY_HZ,
                    )
                );
                let probe_pwm_channel = hwa::HwiResource::new(device::PROBE_PWM_CHANNEL);
            }
        }

        //#endregion

        //#region "with-laser-or-spindle"

        // The TTL input of a laser module, on the RGB header (5 V, GND, GPIO24): slice 4 A, a bank
        // of its own (5 kHz). The RGB LEDs are not driven by printhor. GPIO25 (slice 4 B) stays the
        // Z-STOP input: the slice only drives channel A
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-laser-or-spindle")] {
                let laser_pwm = hwa::make_static_sync_controller!(
                    "PwmLaser",
                    types::LaserPwmMutexStrategy,
                    device::PwmLaser::new(
                        [Some(embassy_rp::pwm::Pwm::new_output_a(
                            p.PWM_SLICE4, p.PIN_24, embassy_rp::pwm::Config::default()
                        ))],
                        LASER_PWM_FREQUENCY_HZ,
                    )
                );
                let laser_pwm_channel = hwa::HwiResource::new(device::LASER_PWM_CHANNEL);
            }
        }

        //#endregion

        //#region "Heaters and fans"

        cfg_if::cfg_if! {
            if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-fan-layer", feature = "with-fan-extra-1", feature = "with-coolant"))] {
                let pwm_power = hwa::make_static_sync_controller!(
                    "PwmPower",
                    types::PowerPwmMutexStrategy,
                    device::PwmPower::new(
                        [
                            {
                                // FAN1: GPIO17 (slice 0 B)
                                #[cfg(feature = "with-fan-layer")]
                                { Some(embassy_rp::pwm::Pwm::new_output_b(p.PWM_SLICE0, p.PIN_17, embassy_rp::pwm::Config::default())) }
                                #[cfg(not(feature = "with-fan-layer"))]
                                { None }
                            },
                            {
                                // FAN2: GPIO18 (slice 1 A)
                                #[cfg(feature = "with-fan-extra-1")]
                                { Some(embassy_rp::pwm::Pwm::new_output_a(p.PWM_SLICE1, p.PIN_18, embassy_rp::pwm::Config::default())) }
                                #[cfg(not(feature = "with-fan-extra-1"))]
                                { None }
                            },
                            {
                                // HB: GPIO21 (slice 2 B) and FAN3: GPIO20 (slice 2 A, the coolant)
                                #[cfg(all(feature = "with-hot-bed", feature = "with-coolant"))]
                                { Some(embassy_rp::pwm::Pwm::new_output_ab(p.PWM_SLICE2, p.PIN_20, p.PIN_21, embassy_rp::pwm::Config::default())) }
                                #[cfg(all(feature = "with-hot-bed", not(feature = "with-coolant")))]
                                { Some(embassy_rp::pwm::Pwm::new_output_b(p.PWM_SLICE2, p.PIN_21, embassy_rp::pwm::Config::default())) }
                                #[cfg(all(not(feature = "with-hot-bed"), feature = "with-coolant"))]
                                { Some(embassy_rp::pwm::Pwm::new_output_a(p.PWM_SLICE2, p.PIN_20, embassy_rp::pwm::Config::default())) }
                                #[cfg(not(any(feature = "with-hot-bed", feature = "with-coolant")))]
                                { None }
                            },
                            {
                                // HE: GPIO23 (slice 3 B)
                                #[cfg(feature = "with-hot-end")]
                                { Some(embassy_rp::pwm::Pwm::new_output_b(p.PWM_SLICE3, p.PIN_23, embassy_rp::pwm::Config::default())) }
                                #[cfg(not(feature = "with-hot-end"))]
                                { None }
                            },
                        ],
                        POWER_PWM_FREQUENCY_HZ,
                    )
                );
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed"))] {
                let hotend_hotbed_adc = hwa::make_static_async_controller!(
                    "AdcHotendHotbedController",
                    types::HotEndHotBedAdcMutexStrategy,
                    io::adc::AdcWrapper::new(embassy_rp::adc::Adc::new(
                        p.ADC, BoardIrqs, embassy_rp::adc::Config::default()
                    ))
                );
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-hot-end")] {
                let hot_end_adc = hotend_hotbed_adc.clone();
                let hot_end_adc_pin = hwa::HwiResource::new(
                    embassy_rp::adc::Channel::new_pin(p.PIN_27, embassy_rp::gpio::Pull::None)
                );
                let hot_end_pwm = pwm_power.clone();
                let hot_end_pwm_channel = hwa::HwiResource::new(device::HOT_END_PWM_CHANNEL);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-hot-bed")] {
                let hot_bed_adc = hotend_hotbed_adc.clone();
                let hot_bed_adc_pin = hwa::HwiResource::new(
                    embassy_rp::adc::Channel::new_pin(p.PIN_26, embassy_rp::gpio::Pull::None)
                );
                let hot_bed_pwm = pwm_power.clone();
                let hot_bed_pwm_channel = hwa::HwiResource::new(device::HOT_BED_PWM_CHANNEL);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-fan-layer")] {
                let fan_layer_pwm = pwm_power.clone();
                let fan_layer_pwm_channel = hwa::HwiResource::new(device::FAN_LAYER_PWM_CHANNEL);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-fan-extra-1")] {
                let fan_extra1_pwm = pwm_power.clone();
                let fan_extra1_pwm_channel = hwa::HwiResource::new(device::FAN_EXTRA_1_PWM_CHANNEL);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-coolant")] {
                // FAN3: the pump or the valve of the coolant. On/off: M7/M8 full on
                let coolant_pwm = pwm_power.clone();
                let coolant_pwm_channel = hwa::HwiResource::new(device::COOLANT_PWM_CHANNEL);
            }
        }

        //#endregion

        hwa::HwiContext {
            sys_watch_dog: hwa::make_static_async_controller!(
                "WatchDogController",
                types::WatchDogMutexStrategy,
                device::Watchdog::new(p.WATCHDOG)
            ),
            #[cfg(feature = "with-serial-usb")]
            serial_usb_tx,
            #[cfg(feature = "with-serial-usb")]
            serial_usb_rx_stream,
            #[cfg(feature = "with-serial-port-1")]
            serial_port_1_tx,
            #[cfg(feature = "with-serial-port-1")]
            serial_port_1_rx_stream,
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
            #[cfg(feature = "with-fan-extra-1")]
            fan_extra1_pwm,
            #[cfg(feature = "with-fan-extra-1")]
            fan_extra1_pwm_channel,
            #[cfg(feature = "with-coolant")]
            coolant_pwm,
            #[cfg(feature = "with-coolant")]
            coolant_pwm_channel,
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
            #[cfg(feature = "with-motion-core")]
            motion_core: p.CORE1,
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
        if #[cfg(all(feature = "with-motion", not(feature = "with-motion-core")))] {

            /// The step ticker is the SysTick of core 0, clocked by the system clock, at the
            /// highest exception priority (every interrupt is below it)
            fn setup_ticker() {
                unsafe {
                    let mut p = cortex_m::Peripherals::steal();
                    let mut syst = p.SYST;
                    syst.set_clock_source(cortex_m::peripheral::syst::SystClkSource::Core);
                    let reload: u32 = ((embassy_rp::clocks::clk_sys_freq() / Contract::STEP_PLANNER_CLOCK_FREQUENCY) - 1).max(1);
                    hwa::info!(
                        "SYST reload set to {} ({} Hz)",
                        reload,
                        Contract::STEP_PLANNER_CLOCK_FREQUENCY
                    );
                    syst.set_reload(reload);
                    syst.clear_current();
                    p.SCB.set_priority(cortex_m::peripheral::scb::SystemHandler::SysTick, 0);
                }
            }

            fn pause_ticker() {
                unsafe {
                    let p = cortex_m::Peripherals::steal();
                    let mut syst = p.SYST;
                    syst.disable_counter();
                    syst.disable_interrupt();
                }
                hwa::debug!("Ticker Paused");
            }

            fn resume_ticker() {
                unsafe {
                    let p = cortex_m::Peripherals::steal();
                    let mut syst = p.SYST;
                    syst.clear_current();
                    syst.enable_counter();
                    syst.enable_interrupt();
                }
                hwa::debug!("Ticker Resumed");
            }
        }
        else if #[cfg(feature = "with-motion-core")] {

            /// The step ticker is the wrap interrupt of the PWM slice [step_ticker::SLICE] (no pin),
            /// enabled in the NVIC of core 1 only (see [Contract::launch_motion_core]): it always
            /// steps on core 1, whatever core starts or stops it (the SysTick is private to each
            /// core). The period is exact: 133 MHz / 50 kHz = 2660 cycles
            fn setup_ticker() {
                step_ticker::setup(Contract::STEP_PLANNER_CLOCK_FREQUENCY);
            }

            fn pause_ticker() {
                step_ticker::stop();
                hwa::debug!("Ticker Paused");
            }

            fn resume_ticker() {
                step_ticker::start();
                hwa::debug!("Ticker Resumed");
            }

            type MotionCore = embassy_rp::Peri<'static, embassy_rp::peripherals::CORE1>;

            /// Core 1 runs its own executor with the motion tasks (`init`) and a heartbeat, which
            /// the watchdog checks (see [device::MOTION_CORE_HEARTBEAT]). Its interrupts are the
            /// step ticker (the highest priority) and the inter-core FIFO (embassy-rp: core 1 is
            /// paused while the flash is written)
            fn launch_motion_core<F>(core: Self::MotionCore, init: F)
            where
                F: FnOnce(embassy_executor::Spawner) + Send + 'static,
            {
                let stack = hwa::make_static_ref!(
                    "MotionCoreStack",
                    embassy_rp::multicore::Stack<MOTION_CORE_STACK_SIZE>,
                    embassy_rp::multicore::Stack::new()
                );
                embassy_rp::multicore::spawn_core1(core, stack, move || {
                    {
                        use embassy_rp::interrupt::{InterruptExt, Priority};
                        // The NVIC is private to each core: this enables it on core 1 only
                        embassy_rp::interrupt::PWM_IRQ_WRAP.set_priority(Priority::P0);
                        unsafe { embassy_rp::interrupt::PWM_IRQ_WRAP.enable() };
                    }
                    let executor = hwa::make_static_ref!(
                        "MotionCoreExecutor",
                        embassy_executor::Executor,
                        embassy_executor::Executor::new()
                    );
                    executor.run(move |spawner| {
                        match motion_core_heartbeat() {
                            Ok(token) => spawner.spawn(token),
                            Err(_) => hwa::raise_init_failure("motion core heartbeat task"),
                        }
                        init(spawner)
                    })
                });
                hwa::info!("Motion core (core 1) started");
            }
        }
    }
}

/// The stack of core 1 (the motion core): the poll of its tasks (their state is static). The
/// planning (look-ahead chaining) is its deepest call chain
#[cfg(feature = "with-motion-core")]
const MOTION_CORE_STACK_SIZE: usize = 32 * 1024;

/// Advances the heartbeat of the motion core (see [device::MOTION_CORE_HEARTBEAT])
#[cfg(feature = "with-motion-core")]
#[embassy_executor::task(pool_size = 1)]
async fn motion_core_heartbeat() -> ! {
    use core::sync::atomic::Ordering;
    loop {
        // A single writer: no read-modify-write needed (the M0+ has no atomic one)
        let beat = device::MOTION_CORE_HEARTBEAT.load(Ordering::Relaxed);
        device::MOTION_CORE_HEARTBEAT.store(beat.wrapping_add(1).max(1), Ordering::Relaxed);
        embassy_time::Timer::after_millis(device::MOTION_CORE_HEARTBEAT_MS).await;
    }
}

/// The step ticker of the motion core: a PWM slice without pins used as a periodic timer
#[cfg(feature = "with-motion-core")]
mod step_ticker {
    use embassy_rp::pac;

    /// A slice whose pins (GPIO14, GPIO15) are used as GPIOs: its PWM function is never selected
    pub const SLICE: usize = 7;

    /// The atomic set/clear aliases of an RP2040 peripheral register (+0x2000 / +0x3000): a bit
    /// changes without a read-modify-write, so either core can do it at any time
    fn set_bits<T: Copy>(reg: pac::common::Reg<T, pac::common::RW>, mask: u32) {
        unsafe { core::ptr::write_volatile((reg.as_ptr() as usize + 0x2000) as *mut u32, mask) }
    }
    fn clear_bits<T: Copy>(reg: pac::common::Reg<T, pac::common::RW>, mask: u32) {
        unsafe { core::ptr::write_volatile((reg.as_ptr() as usize + 0x3000) as *mut u32, mask) }
    }

    /// The CSR enable bit
    const CSR_EN: u32 = 1;

    /// Configures the slice to wrap at `frequency_hz` (stopped) and enables its wrap interrupt in
    /// the PWM block (the NVIC of core 1 enables it there, see `launch_motion_core`)
    pub fn setup(frequency_hz: u32) {
        let cycles = embassy_rp::clocks::clk_sys_freq() / frequency_hz.max(1);
        let divider = cycles.div_ceil(0x1_0000).clamp(1, 255);
        let top = (cycles / divider).clamp(2, 0x1_0000) - 1;
        let ch = pac::PWM.ch(SLICE);
        ch.csr().write(|w| {
            w.set_en(false);
            w.set_ph_correct(false);
            w.set_divmode(pac::pwm::vals::Divmode::DIV);
        });
        ch.div().write(|w| {
            w.set_int(divider as u8);
            w.set_frac(0);
        });
        ch.top().write(|w| w.set_top(top as u16));
        ch.ctr().write(|w| w.set_ctr(0));
        pac::PWM.intr().write(|w| w.0 = 1 << SLICE);
        set_bits(pac::PWM.inte(), 1 << SLICE);
        printhor_hwa_common::info!(
            "Step ticker: PWM slice {} wraps every {} cycles ({} Hz), on core 1",
            SLICE,
            divider * (top + 1),
            frequency_hz
        );
    }

    pub fn start() {
        let ch = pac::PWM.ch(SLICE);
        ch.ctr().write(|w| w.set_ctr(0));
        pac::PWM.intr().write(|w| w.0 = 1 << SLICE);
        set_bits(ch.csr(), CSR_EN);
    }

    pub fn stop() {
        clear_bits(pac::PWM.ch(SLICE).csr(), CSR_EN);
        pac::PWM.intr().write(|w| w.0 = 1 << SLICE);
    }

    /// The step tick (core 1): the handler of the vector table (as `bind_interrupts!` defines it),
    /// in RAM with the rest of the step interrupt
    #[unsafe(no_mangle)]
    #[unsafe(link_section = ".data.ram_func")]
    unsafe extern "C" fn PWM_IRQ_WRAP() {
        // Acknowledged first: a tick longer than the period is followed by the next one
        pac::PWM.intr().write(|w| w.0 = 1 << SLICE);
        unsafe { super::do_tick() }
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-motion")] {
        unsafe extern "Rust" {
            fn do_tick();
        }

        #[cfg(not(feature = "with-motion-core"))]
        use cortex_m_rt::exception;
        #[cfg(not(feature = "with-motion-core"))]
        #[exception]
        #[unsafe(link_section = ".data.ram_func")]
        fn SysTick() {
            unsafe {
                do_tick();
            }
        }
    }
}
