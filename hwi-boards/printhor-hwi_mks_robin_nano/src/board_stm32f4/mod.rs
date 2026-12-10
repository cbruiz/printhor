//! HWI module for MKS Robin Nano v3.1
//!
//! <https://github.com/embassy-rs/stm32-data-generated/blob/main/data/chips/STM32F407VE.json>
//!

use hwa::HwiContract;
use printhor_hwa_common as hwa;

pub(crate) mod device;
pub(crate) mod io;

// The motion on its own core needs a second core: the STM32F407 has one
#[cfg(feature = "with-motion-core")]
compile_error!("MKS Robin Nano V3.1: `with-motion-core` needs a dual-core MCU and the STM32F407 has a single core (only the SKR Pico implements it)");
pub(crate) mod types;
pub(crate) mod comm;
#[cfg(feature = "step-engine-dma")]
mod step_engine;

/// The interrupt priorities of the motion (`step-engine-dma`)
#[cfg(feature = "step-engine-dma")]
mod irq_priority {
    use embassy_stm32::interrupt::Priority;
    /// The step engine's interrupt (TIM8_CC), level 0 with the step ticker (SysTick), which only
    /// runs while the engine is stopped
    pub const STEP_ENGINE: Priority = Priority::P0;
}

#[global_allocator]
static HEAP: embedded_alloc::LlffHeap = embedded_alloc::LlffHeap::empty();

/// The channel of the M117 messages (the display): `serial-usb`, `serial-port-1`, `serial-port-2` or
/// `internal` (no port). Overridable at build time with the `DISPLAY_CHANNEL` environment variable
#[cfg(feature = "with-serial-port-1")]
#[const_env::env_item("DISPLAY_CHANNEL")]
const DISPLAY_CHANNEL: &str = "serial-port-1";
/// The channel of the M117 messages (the display): `serial-usb`, `serial-port-1`, `serial-port-2` or
/// `internal` (no port). Overridable at build time with the `DISPLAY_CHANNEL` environment variable
#[cfg(not(feature = "with-serial-port-1"))]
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
    const MACHINE_BOARD: &'static str = "MKS_ROBIN_NANO_V3.1";
    /// ARM Cortex M4F @168MHZ, 192kB SRAM, 512kB Program
    const MACHINE_PROCESSOR: &'static str = "STM32F407VET6";

    const PROCESSOR_SYS_CK_MHZ: u32 = 168_000_000;

    /// Two extruders (`NUM_EXTRUDERS`): the E0 and E1 sockets, the second hot-end on HE1 + TH2
    /// (instead of the chamber or the coolant)
    #[cfg(feature = "with-e-axis")]
    const MAX_EXTRUDERS: usize = 2;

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
            cfg_if::cfg_if! {
                if #[cfg(feature = "with-motion-core-xy-kinematics")] {
                     const DEFAULT_WORLD_SIZE_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_WORLD_SIZE_FU", x=220.0, y=220.0, z=220.0)
                    };

                    const DEFAULT_WORLD_CENTER_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_WORLD_CENTER_FU", x=110.0, y=110.0, z=110.0)
                    };

                    /// The homing feed rates of the fixed step rates the homing takes without them
                    /// (2000 steps/s on X/Y and 1000 steps/s on Z, the slow approaches a quarter):
                    /// 100 steps/mm on X/Y and 20 steps/mm on Z
                    const HOMING_FEED_RATE_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "HOMING_FEED_RATE_PS", x=20.0, y=20.0, z=50.0)
                    };

                    const DEFAULT_MAX_SPEED_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_SPEED_PS", x=500.0, y=500.0, z=100.0, e=300.0)
                    };

                    const DEFAULT_MAX_ACCEL_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_ACCEL_PS", x=9800.0, y=9800.0, z=4800.0, e=9800.0)
                    };

                    const DEFAULT_MAX_JERK_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_JERK_PS", x=19600.0, y=19600.0, z=9600.0, e=19600.0)
                    };

                    const DEFAULT_TRAVEL_SPEED_PS: hwa::math::Real = const {
                        hwa::make_real!(env = "DEFAULT_TRAVEL_SPEED_PS", 600.0)
                    };

                    const DEFAULT_UNITS_PER_WU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_UNITS_PER_WU", x=50.0, y=50.0, z=10.0, e=50.0)
                    };


                    const DEFAULT_MICRO_STEPS_PER_AXIS: hwa::math::TVector<u16> = const {
                        hwa::make_vector!(env = "DEFAULT_MICRO_STEPS_PER_AXIS", x=8, y=8, z=8, e=4)
                    };

                    // 500 Hz (benchmark 2026-11-27): the second-order DDA follows the S-curve
                    // starts within the tick quantization even at j = 500000 mm/s³ (at 100 Hz the
                    // first steps were off by up to 2 step periods). ~54 µs per window on the F407.
                    // The rest (minimum) speed is 2·f/steps per mm: 10 mm/s at 100 steps/mm
                    #[const_env::env_item("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY")]
                    const MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY: u32 = 500;

                    // 200 kHz (benchmark 2026-11-27, see MKS_perf.md): one step per tick and motor,
                    // so 2000 mm/s at 100 steps/mm, and the step interval jitters by one tick (5 µs:
                    // 15% of the step period at 300 mm/s). ~1.2 µs per tick: 24-29% of the CPU
                    #[const_env::env_item("STEP_PLANNER_CLOCK_FREQUENCY")]
                    const STEP_PLANNER_CLOCK_FREQUENCY: u32 = 200_000;

                    #[const_env::env_item("SEGMENT_QUEUE_SIZE")]
                    const SEGMENT_QUEUE_SIZE: u8 = 10;
                }
                else if #[cfg(feature = "with-motion-delta-kinematics")] {
                    compile_error!("Not implemented");
                }
                else if #[cfg(feature = "with-motion-anthropomorphic-kinematics")] {
                    compile_error!("Not implemented");
                }
                else {
                    // Assuming #[cfg(feature = "with-motion-cartessian-kinematics")]
                    const DEFAULT_WORLD_SIZE_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_WORLD_SIZE_FU", x=220.0, y=220.0, z=220.0)
                    };

                    const DEFAULT_WORLD_CENTER_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_WORLD_CENTER_FU", x=110.0, y=110.0, z=110.0)
                    };

                    /// The homing feed rates of the fixed step rates the homing takes without them
                    /// (2000 steps/s on X/Y and 1000 steps/s on Z, the slow approaches a quarter):
                    /// 100 steps/mm on X/Y and 20 steps/mm on Z
                    const HOMING_FEED_RATE_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "HOMING_FEED_RATE_PS", x=20.0, y=20.0, z=50.0)
                    };

                    const DEFAULT_MAX_SPEED_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_SPEED_PS", x=500.0, y=500.0, z=100.0, e=300.0)
                    };

                    const DEFAULT_MAX_ACCEL_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_ACCEL_PS", x=9800.0, y=9800.0, z=4800.0, e=9800.0)
                    };

                    const DEFAULT_MAX_JERK_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_JERK_PS", x=19600.0, y=19600.0, z=9600.0, e=19600.0)
                    };

                    const DEFAULT_TRAVEL_SPEED_PS: hwa::math::Real = const {
                        hwa::make_real!(env = "DEFAULT_TRAVEL_SPEED_PS", 600.0)
                    };

                    const DEFAULT_UNITS_PER_WU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_UNITS_PER_WU", x=50.0, y=50.0, z=10.0, e=50.0)
                    };


                    const DEFAULT_MICRO_STEPS_PER_AXIS: hwa::math::TVector<u16> = const {
                        hwa::make_vector!(env = "DEFAULT_MICRO_STEPS_PER_AXIS", x=8, y=8, z=8, e=4)
                    };

                    // 500 Hz (benchmark 2026-11-27): the second-order DDA follows the S-curve
                    // starts within the tick quantization even at j = 500000 mm/s³ (at 100 Hz the
                    // first steps were off by up to 2 step periods). ~54 µs per window on the F407.
                    // The rest (minimum) speed is 2·f/steps per mm: 10 mm/s at 100 steps/mm
                    #[const_env::env_item("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY")]
                    const MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY: u32 = 500;

                    // 200 kHz (benchmark 2026-11-27, see MKS_perf.md): one step per tick and motor,
                    // so 2000 mm/s at 100 steps/mm, and the step interval jitters by one tick (5 µs:
                    // 15% of the step period at 300 mm/s). ~1.2 µs per tick: 24-29% of the CPU
                    #[const_env::env_item("STEP_PLANNER_CLOCK_FREQUENCY")]
                    const STEP_PLANNER_CLOCK_FREQUENCY: u32 = 200_000;

                    #[const_env::env_item("SEGMENT_QUEUE_SIZE")]
                    const SEGMENT_QUEUE_SIZE: u8 = 10;
                }
            }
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

            /// 4685 Ω: what the builds of the repository took from its `.cargo/config.toml` until it
            /// left the value to each board (a slight correction of the nominal 4.7 kΩ, 2024)
            #[const_env::env_item("HOT_END_THERM_PULL_UP_RESISTANCE")]
            const HOT_END_THERM_PULL_UP_RESISTANCE: f32 = 4685.0;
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

            /// 4685 Ω: what the builds of the repository took from its `.cargo/config.toml` until it
            /// left the value to each board (a slight correction of the nominal 4.7 kΩ, 2024)
            #[const_env::env_item("HOT_BED_THERM_PULL_UP_RESISTANCE")]
            const HOT_BED_THERM_PULL_UP_RESISTANCE: f32 = 4685.0;
        }
    }
    cfg_if::cfg_if! {
        if #[cfg(feature="with-chamber")] {
            // TH2: 4.7K pull-up to 3.3V (R57), NTC to GND, ratiometric as the others
            #[const_env::env_item("CHAMBER_ADC_V_REF_DEFAULT_MV")]
            const CHAMBER_ADC_V_REF_DEFAULT_MV: u16 = 3300;

            #[const_env::env_item("CHAMBER_ADC_V_REF_DEFAULT_SAMPLE")]
            const CHAMBER_ADC_V_REF_DEFAULT_SAMPLE: u16 = 4095;

            /// NTC 100K B3950
            #[const_env::env_item("CHAMBER_THERM_BETA")]
            const CHAMBER_THERM_BETA: f32 = 3950.0;

            #[const_env::env_item("CHAMBER_THERM_NOMINAL_RESISTANCE")]
            const CHAMBER_THERM_NOMINAL_RESISTANCE: f32 = 100000.0;

            #[const_env::env_item("CHAMBER_THERM_PULL_UP_RESISTANCE")]
            const CHAMBER_THERM_PULL_UP_RESISTANCE: f32 = 4700.0;
        }
    }

    //#endregion

    //#region Customization of Mutex types [...]

    type EventBusPubSubMutexType = types::EventBusPubSubMutexType;
    type WatchDogMutexStrategy = types::WatchDogMutexStrategy;

    cfg_if::cfg_if! {
        if #[cfg(any(feature = "with-motion", feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))] {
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
            #[const_env::env_item("SERIAL_USB_PACKET_SIZE")]
            const SERIAL_USB_PACKET_SIZE: usize = 64;

            type SerialUsbTx = types::SerialUsbTxMutexStrategy;
            type SerialUsbRx = io::serial_usb::SerialUsbInputStream;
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
        if #[cfg(feature = "with-spi")] {
            #[const_env::env_item("SPI_FREQUENCY")]
            const SPI_FREQUENCY: u32 = 20_000_000;
            type SpiController = types::Spi3MutexStrategyType;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-i2c")] {
            #[const_env::env_item("I2C_FREQUENCY")]
            const I2C_FREQUENCY: u32 = 100_000;
            type I2cMotionMutexStrategy = types::I2cMutexStrategyType;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            type StepActuatorMutexStrategy = types::StepActuatorMuxtexStrategy;
            type StepActuator = device::StepActuator;
        }
    }

    /// TIM8 and the DMA streams writing the ports (see [step_engine])
    #[cfg(feature = "step-engine-dma")]
    type StepEngine = step_engine::MksStepEngine;

    /// What the step engine keeps up with, all the motors together: X alone at 160 mm/s at 400
    /// steps/mm. Measured on the bench (pulsed, 2026-12-09): the engine runs clean up to 80K
    /// steps/s with the steps of two motors apart (86 % of the CPU), to 88K with one motor and to
    /// 96K and more with two together (a diagonal at 45º); at 64K it takes 75 % at most, and the
    /// host is answered within 3 ms
    #[cfg(all(feature = "with-motion", feature = "step-engine-dma"))]
    #[const_env::env_item("MAX_STEP_RATE")]
    const MAX_STEP_RATE: u32 = 64000;

    cfg_if::cfg_if! {
        if #[cfg(all(feature = "with-motion", feature = "with-motion-broadcast"))] {
            type MotionBroadcastChannelMutexType = types::MotionBroadcastChannelMutexType;

            type MotionSenderMutexStrategy = types::MotionSenderMutexStrategy;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-ps-on")] {
            type PSOnMutexStrategy = types::PSOnMutexStrategy;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-eeprom")] {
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
        if #[cfg(all(feature = "with-hot-end", multi_extruder))] {
            type ExtraHotEndAdc = types::ExtraHotEndAdcMutexStrategy;
            type ExtraHotEndAdcPin = hwa::HwiResource<device::ExtraHotEndAdcPin>;
            type ExtraHotEndPwm = types::ExtraHotEndPwmMutexStrategy;
            type ExtraHotEndPwmChannel = hwa::HwiResource<device::ExtraHotEndPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-chamber")] {
            type ChamberAdc = types::ChamberAdcMutexStrategy;
            type ChamberAdcPin = hwa::HwiResource<device::ChamberAdcPin>;
            type ChamberPwm = types::ChamberPwmMutexStrategy;
            type ChamberPwmChannel = hwa::HwiResource<device::ChamberPwmChannel>;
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

        cfg_if::cfg_if! {
            if #[cfg(not(feature = "without-bootloader"))] {
                // Reset bootloader state

                // RCC: Enable HSI and wait for it to be ready
                embassy_stm32::pac::RCC.cr().modify(|w| {
                    w.set_hsion(true)
                });
                while !embassy_stm32::pac::RCC.cr().read().hsirdy() {}

                // RCC: Reset CFGR to defaults
                embassy_stm32::pac::RCC.cfgr().modify(|w| {
                    w.set_sw(embassy_stm32::pac::rcc::vals::Sw::HSI);
                    w.set_sws(embassy_stm32::pac::rcc::vals::Sw::HSI);
                    w.set_hpre(embassy_stm32::pac::rcc::vals::Hpre::DIV1);
                    w.set_ppre1(embassy_stm32::pac::rcc::vals::Ppre::DIV1);
                    w.set_ppre2(embassy_stm32::pac::rcc::vals::Ppre::DIV1);
                    w.set_mco1en(false);
                    w.set_mco2en(false);
                });

                // RCC: Enable HSI only. Wait for PLL to be unready
                embassy_stm32::pac::RCC.cr().write(|w| {
                    w.set_hsion(true)
                });
                while embassy_stm32::pac::RCC.cr().read().pllrdy() {}

                // Reset values from datasheet
                embassy_stm32::pac::RCC.pllcfgr().write_value(embassy_stm32::pac::rcc::regs::Pllcfgr(0x24003010));
                embassy_stm32::pac::RCC.cir().write_value(embassy_stm32::pac::rcc::regs::Cir(0x000000000));
                embassy_stm32::pac::RCC.ahb1enr().write_value(embassy_stm32::pac::rcc::regs::Ahb1enr(0x00100000));
                embassy_stm32::pac::RCC.ahb2enr().write_value(embassy_stm32::pac::rcc::regs::Ahb2enr(0x000000000));
                embassy_stm32::pac::RCC.ahb3enr().write_value(embassy_stm32::pac::rcc::regs::Ahb3enr(0x000000000));
                embassy_stm32::pac::RCC.apb1enr().write_value(embassy_stm32::pac::rcc::regs::Apb1enr(0x00000000));
                embassy_stm32::pac::RCC.apb2enr().write_value(embassy_stm32::pac::rcc::regs::Apb2enr(0x00000000));
                embassy_stm32::pac::RCC.ahb1lpenr().write_value(embassy_stm32::pac::rcc::regs::Ahb1lpenr(0x7E6791FF));
                embassy_stm32::pac::RCC.ahb2lpenr().write_value(embassy_stm32::pac::rcc::regs::Ahb2lpenr(0x000000F1));
                embassy_stm32::pac::RCC.ahb3lpenr().write_value(embassy_stm32::pac::rcc::regs::Ahb3lpenr(0x00000001));
                embassy_stm32::pac::RCC.apb1lpenr().write_value(embassy_stm32::pac::rcc::regs::Apb1lpenr(0x36FEC9FF));
                embassy_stm32::pac::RCC.apb2lpenr().write_value(embassy_stm32::pac::rcc::regs::Apb2lpenr(0x00075F33));
                embassy_stm32::pac::RCC.plli2scfgr().write_value(embassy_stm32::pac::rcc::regs::Plli2scfgr(0x20003000));

                // VTOR is set by cortex-m-rt (`set-vtor`) in the reset handler, to the vector table
                // as linked (`mks_robin_nano_3_1/memory.x`), before any interrupt can be taken. A
                // hard-coded value here mismatched the link address once and every interrupt
                // vectored into code, locking up the core
                unsafe {
                    // Only read by the log (absent without one)
                    #[allow(unused_variables)]
                    let p = cortex_m::Peripherals::steal();
                    hwa::info!("VTOR at {:#x}", p.SCB.vtor.read());
                }
            }
        }

        //#endregion

        //#region "RCC setup"

        let mut config = embassy_stm32::Config::default();
        config.rcc.hse = Some(embassy_stm32::rcc::Hse {
            freq: embassy_stm32::time::Hertz(8_000_000),
            mode: embassy_stm32::rcc::HseMode::Oscillator,
        });
        config.rcc.pll_src = embassy_stm32::rcc::PllSource::HSE;
        config.rcc.pll = Some(embassy_stm32::rcc::Pll {
            prediv: embassy_stm32::rcc::PllPreDiv::DIV4,
            mul: embassy_stm32::rcc::PllMul::MUL168,
            divp: Some(embassy_stm32::rcc::PllPDiv::DIV2), // 8mhz / 4 * 168 / 2 = 168Mhz.
            divq: Some(embassy_stm32::rcc::PllQDiv::DIV7), // 8mhz / 4 * 168 / 7 = 48Mhz.
            divr: None,
        });
        config.rcc.ahb_pre = embassy_stm32::rcc::AHBPrescaler::DIV1;
        config.rcc.apb1_pre = embassy_stm32::rcc::APBPrescaler::DIV4;
        config.rcc.apb2_pre = embassy_stm32::rcc::APBPrescaler::DIV2;
        config.rcc.sys = embassy_stm32::rcc::Sysclk::PLL1_P;
        config.rcc.mux.clk48sel = embassy_stm32::rcc::mux::Clk48sel::PLL1_Q;

        let p = embassy_stm32::init(config);

        // ART accelerator: embassy only writes the flash latency (5 wait states at 168 MHz), which
        // leaves the instruction/data caches and the prefetch off: every flash fetch then stalls
        // the core. The caches are reset while disabled (RM0090 3.5.2), then turned on
        {
            let acr = embassy_stm32::pac::FLASH.acr();
            acr.modify(|w| {
                w.set_icen(false);
                w.set_dcen(false);
            });
            acr.modify(|w| {
                w.set_icrst(true);
                w.set_dcrst(true);
            });
            acr.modify(|w| {
                w.set_icrst(false);
                w.set_dcrst(false);
            });
            acr.modify(|w| {
                w.set_prften(true);
                w.set_icen(true);
                w.set_dcen(true);
            });
            hwa::info!("Flash ART on (prefetch, I-cache, D-cache)");
        }

        //#endregion

        //#region "with-serial-usb"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-serial-usb")] {

                embassy_stm32::bind_interrupts!(struct UsbIrqs {
                    OTG_FS => embassy_stm32::usb::InterruptHandler<embassy_stm32::peripherals::USB_OTG_FS>;
                });

                hwa::info!("Creating USB Driver");
                let usb_cfg = embassy_stm32::usb::Config::default();

                type EndpointBufferType = [u8; 256];
                let buff = hwa::make_static_ref!(
                    "USB Endpoint buffer",
                    EndpointBufferType,
                    [0; 256]
                );
                let drv = embassy_stm32::usb::Driver::new_fs(p.USB_OTG_FS, UsbIrqs, p.PA12, p.PA11, buff, usb_cfg);
                let mut usb_serial_device = io::serial_usb::SerialUsbDevice::new(
                    drv
                );
                hwa::info!("Spawning USB Driver Task");
                usb_serial_device.spawn(_spawner);

                let (usb_serial_rx_device, sender) = usb_serial_device.split();
                let serial_usb_tx = hwa::make_static_async_controller!(
                    "UsbSerialTxController",
                    types::SerialUsbTxMutexStrategy,
                    sender
                );

                let serial_usb_rx_stream = device::SerialUsbInputStream::new(usb_serial_rx_device);
            }
        }

        //#endregion

        //#region "with-serial-port-1"

        cfg_if::cfg_if! {
            if #[cfg(all(feature = "with-serial-port-1"))] {

                embassy_stm32::bind_interrupts!(struct SerialPort1IRQs {
                    USART1 => embassy_stm32::usart::InterruptHandler<embassy_stm32::peripherals::USART1>;
                    DMA2_STREAM7 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA2_CH7>;
                    DMA2_STREAM5 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA2_CH5>;
                });

                let mut cfg = embassy_stm32::usart::Config::default();
                cfg.baudrate = Self::SERIAL_PORT1_BAUD_RATE;
                cfg.data_bits = embassy_stm32::usart::DataBits::DataBits8;
                cfg.stop_bits = embassy_stm32::usart::StopBits::STOP1;
                cfg.parity = embassy_stm32::usart::Parity::ParityNone;
                cfg.detect_previous_overrun = true;

                // UNAVOIDABLE-PANIC: the UART is configured from build constants (baud rate, 8N1) on the
                // fixed clock of the board: it fails at every boot or never (a baud rate that clock cannot
                // produce). The port is part of the board's types: there is no board without it to go on with
                let (serial_port_1_tx_device, serial_port_1_rx_device) = embassy_stm32::usart::Uart::new(
                    p.USART1, p.PA10, p.PA9,
                    p.DMA2_CH7, p.DMA2_CH5, SerialPort1IRQs,
                    cfg,
                ).expect("Ready").split();
                let serial_port_1_tx = hwa::make_static_async_controller!(
                    "SerialPort1Tx",
                    types::SerialPort1TxMutexStrategy,
                    hwa::SerialTxWrapper::new(serial_port_1_tx_device, Self::SERIAL_PORT1_BAUD_RATE)
                );
                let serial_port_1_rx_stream = device::SerialPort1Rx::new(serial_port_1_rx_device);
            }
        }

        //#endregion

        //#region "with-serial-port-1"

        cfg_if::cfg_if! {
            if #[cfg(all(feature = "with-serial-port-2"))] {

                embassy_stm32::bind_interrupts!(struct SerialPort2IRQs {
                    USART3 => embassy_stm32::usart::InterruptHandler<embassy_stm32::peripherals::USART3>;
                    DMA1_STREAM4 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH4>;
                    DMA1_STREAM1 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH1>;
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
                    p.USART3, p.PB11, p.PB10,
                    p.DMA1_CH4, p.DMA1_CH1, SerialPort2IRQs,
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

        //#region "with-spi"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-spi")] {
                // SPI3_RX uses DMA1 stream 2 (instead of stream 0), which is left for I2C1_RX
                embassy_stm32::bind_interrupts!(struct Spi3IRQs {
                    DMA1_STREAM5 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH5>;
                    DMA1_STREAM2 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH2>;
                });
                let spi3 = {
                    let mut cfg = embassy_stm32::spi::Config::default();
                    cfg.frequency = embassy_stm32::time::Hertz(Self::SPI_FREQUENCY);
                    hwa::make_static_async_controller!(
                        "SPI1Controller",
                        types::Spi3MutexStrategyType,
                        device::Spi3::new(
                            p.SPI3, p.PC10, p.PC12, p.PC11, p.DMA1_CH5, p.DMA1_CH2, Spi3IRQs, cfg,
                        )
                    )
                };
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(all(feature = "with-spi", not(feature = "step-engine-dma")))] {
                embassy_stm32::bind_interrupts!(struct Spi1IRQs {
                    DMA2_STREAM3 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA2_CH3>;
                    DMA2_STREAM2 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA2_CH2>;
                });
                let spi1 = {
                    let mut cfg = embassy_stm32::spi::Config::default();
                    cfg.frequency = embassy_stm32::time::Hertz(Self::SPI_FREQUENCY);
                    hwa::make_static_async_controller!(
                        "SPI1Controller",
                        types::Spi1MutexStrategyType,
                        device::Spi1::new(
                            p.SPI1, p.PA5, p.PA7, p.PA6, p.DMA2_CH3, p.DMA2_CH2, Spi1IRQs, cfg,
                        )
                    )
                };
            }
            else if #[cfg(feature = "with-spi")] {
                // The step engine takes DMA2 streams 3 and 2 (TIM8_CH2 and the GPIOE port): SPI1
                // on its other streams, 5 (TX) and 0 (RX)
                embassy_stm32::bind_interrupts!(struct Spi1IRQs {
                    DMA2_STREAM5 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA2_CH5>;
                    DMA2_STREAM0 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA2_CH0>;
                });
                let spi1 = {
                    let mut cfg = embassy_stm32::spi::Config::default();
                    cfg.frequency = embassy_stm32::time::Hertz(Self::SPI_FREQUENCY);
                    hwa::make_static_async_controller!(
                        "SPI1Controller",
                        types::Spi1MutexStrategyType,
                        device::Spi1::new(
                            p.SPI1, p.PA5, p.PA7, p.PA6, p.DMA2_CH5, p.DMA2_CH0, Spi1IRQs, cfg,
                        )
                    )
                };
            }
        }

        //#endregion

        //#region "with-sd-card"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-sd-card")] {
                let sd_card_block_device = hwa::sd_card_spi::SPIAdapter::new(
                    spi3.clone(),
                    embassy_stm32::gpio::Output::new(p.PC9,
                        embassy_stm32::gpio::Level::High,
                        embassy_stm32::gpio::Speed::VeryHigh
                    )
                )
                // The card is initialized at <= 400 kHz (SD spec), then used at SPI_FREQUENCY
                .with_frequency_control(
                    |spi, hz| {
                        let mut cfg = embassy_stm32::spi::Config::default();
                        cfg.frequency = embassy_stm32::time::Hertz(hz);
                        let _ = spi.set_config(&cfg);
                    },
                    Self::SPI_FREQUENCY,
                );
            }
        }

        //#endregion

        //#region "with-trinamic"

        // Driver sockets of the MKS Robin Nano V3.1 (as Marlin's pins_MKS_ROBIN_NANO_V3_common.h).
        // E1 is not supported yet: its pins are reserved (see the board README)
        //
        // | Socket | STEP | DIR  | EN   | UART (half duplex) | DIAG (end-stop)   |
        // |--------|------|------|------|--------------------|-------------------|
        // | X      | PE3  | PE2  | PE4  | PD5                | PA15              |
        // | Y      | PE0  | PB9  | PE1  | PD7                | PD2               |
        // | Z      | PB5  | PB4  | PB8  | PD4                | PC8               |
        // | E0     | PD6  | PD3  | PB3  | PD9                | PC4 (Z max)       |
        // | E1     | PD15 | PA1  | PA3  | PD8                | PE7               |
        //
        // The UART is bit-banged at TRINAMIC_UART_BAUD_RATE, every driver at address 0
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-trinamic")] {
                let trinamic_uart = device::TrinamicUart::new(
                    Self::TRINAMIC_UART_BAUD_RATE,
                    #[cfg(feature = "with-x-axis")]
                    comm::trinamic::AnyPinWrapper(embassy_stm32::gpio::Flex::new(p.PD5)),
                    #[cfg(feature = "with-y-axis")]
                    comm::trinamic::AnyPinWrapper(embassy_stm32::gpio::Flex::new(p.PD7)),
                    #[cfg(feature = "with-z-axis")]
                    comm::trinamic::AnyPinWrapper(embassy_stm32::gpio::Flex::new(p.PD4)),
                    #[cfg(feature = "with-e-axis")]
                    comm::trinamic::AnyPinWrapper(embassy_stm32::gpio::Flex::new(p.PD9)),
                    #[cfg(all(feature = "with-e-axis", multi_extruder))]
                    comm::trinamic::AnyPinWrapper(embassy_stm32::gpio::Flex::new(p.PD8)),
                );
            }
        }

        //#endregion

        //#region "with-motion"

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
                    x_endstop_pin: embassy_stm32::gpio::Input::new(p.PA15, embassy_stm32::gpio::Pull::Down),
                    #[cfg(all(feature = "with-endstops", feature = "with-y-axis"))]
                    y_endstop_pin: embassy_stm32::gpio::Input::new(p.PD2, embassy_stm32::gpio::Pull::Down),
                    #[cfg(all(feature = "with-endstops", feature = "with-z-axis"))]
                    z_endstop_pin: embassy_stm32::gpio::Input::new(p.PC8, embassy_stm32::gpio::Pull::Down),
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
                    // The E1 socket (`NUM_EXTRUDERS` 2)
                    #[cfg(all(feature = "with-e-axis", multi_extruder))]
                    e1_step_pin: embassy_stm32::gpio::Output::new(p.PD15, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(all(feature = "with-e-axis", multi_extruder))]
                    e1_dir_pin: embassy_stm32::gpio::Output::new(p.PA1, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(all(feature = "with-e-axis", multi_extruder))]
                    e1_enable_pin: embassy_stm32::gpio::Output::new(p.PA3, embassy_stm32::gpio::Level::High, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(all(feature = "with-e-axis", multi_extruder))]
                    active_extruder: 0,
                };
                #[cfg(feature = "step-engine-dma")]
                step_engine::init(p.TIM8, p.DMA2_CH1, p.DMA2_CH3, p.DMA2_CH4, p.DMA2_CH7);
            }
        }

        //#endregion

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-eeprom")] {
                embassy_stm32::bind_interrupts!(struct EepromIRQs {
                    I2C1_EV => embassy_stm32::i2c::EventInterruptHandler<embassy_stm32::peripherals::I2C1>;
                    I2C1_ER => embassy_stm32::i2c::ErrorInterruptHandler<embassy_stm32::peripherals::I2C1>;
                    DMA1_STREAM6 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH6>;
                    DMA1_STREAM0 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH0>;
                });
                let eeprom = {
                    let mut cfg = embassy_stm32::i2c::Config::default();
                    cfg.frequency = embassy_stm32::time::khz(400);
                    // The board has external pull-ups: the internal ones are just a fallback
                    cfg.sda_pullup = true;
                    cfg.scl_pullup = true;
                    let i2c = device::EepromI2c::new(
                        p.I2C1, p.PB6, p.PB7, p.DMA1_CH6, p.DMA1_CH0, EepromIRQs, cfg,
                    );
                    hwa::make_static_async_controller!(
                        "Eeprom",
                        types::EepromMutexStrategy,
                        device::Eeprom::new(i2c, hwa::eeprom::DEFAULT_I2C_24CXX_ADDRESS)
                    )
                };
            }
        }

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

        // MKS Robin Nano V3.1: HE0 PE5 (TIM9_CH1), H-BED PA0 (TIM5_CH1), FAN2 PB1 (TIM3_CH4),
        // FAN1 PC14 (no timer: on/off), TH1 PC1, TB PC0 and TH2 PA2 (ADC1), HE1 PB0 (TIM3_CH3).
        // Low frequency PWM: it is fine for the heater MOSFETs (low switching losses) and fans.
        cfg_if::cfg_if!{
            if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))] {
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
                        p.TIM9,
                        Some(embassy_stm32::timer::simple_pwm::PwmPin::new(p.PE5, embassy_stm32::gpio::OutputType::PushPull)),
                        None, None, None,
                        embassy_stm32::time::hz(100),
                        embassy_stm32::timer::low_level::CountingMode::EdgeAlignedUp,
                    )
                );
                let hot_end_pwm_channel = hwa::HwiResource::new(embassy_stm32::timer::Channel::Ch1);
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

        // TIM3: FAN2 (PB1, CH4) for the layer fan, HE1 (PB0, CH3: the heater of the second
        // extruder, not supported) for the coolant pump or valve (on/off: M7/M8 full on) or the
        // chamber heater
        cfg_if::cfg_if! {
            if #[cfg(any(feature = "with-fan-layer", feature = "with-coolant", feature = "with-chamber", all(feature = "with-hot-end", multi_extruder)))] {
                let pwm_tim3 = hwa::make_static_sync_controller!(
                    "PwmTim3",
                    types::Tim3PwmMutexStrategy,
                    device::PwmTim3::new(
                        p.TIM3,
                        None,
                        None,
                        {
                            #[cfg(any(feature = "with-coolant", feature = "with-chamber", all(feature = "with-hot-end", multi_extruder)))]
                            { Some(embassy_stm32::timer::simple_pwm::PwmPin::new(p.PB0, embassy_stm32::gpio::OutputType::PushPull)) }
                            #[cfg(not(any(feature = "with-coolant", feature = "with-chamber", all(feature = "with-hot-end", multi_extruder))))]
                            { None }
                        },
                        {
                            #[cfg(feature = "with-fan-layer")]
                            { Some(embassy_stm32::timer::simple_pwm::PwmPin::new(p.PB1, embassy_stm32::gpio::OutputType::PushPull)) }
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

        // The hot-end of the second extruder (`NUM_EXTRUDERS` 2): TH2 (PA2) and HE1 (PB0, TIM3_CH3)
        cfg_if::cfg_if! {
            if #[cfg(all(feature = "with-hot-end", multi_extruder))] {
                let extra_hot_end_adc = hotend_hotbed_adc.clone();
                let extra_hot_end_pwm = pwm_tim3.clone();
                let extra_hot_end_pins = [(
                    hwa::HwiResource::new(p.PA2.degrade_adc()),
                    hwa::HwiResource::new(embassy_stm32::timer::Channel::Ch3),
                )];
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-chamber")] {
                let chamber_adc = hotend_hotbed_adc.clone();
                let chamber_adc_pin = hwa::HwiResource::new(p.PA2.degrade_adc());
                let chamber_pwm = pwm_tim3.clone();
                let chamber_pwm_channel = hwa::HwiResource::new(embassy_stm32::timer::Channel::Ch3);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-fan-extra-1")] {
                let fan_extra1_pwm = hwa::make_static_sync_controller!(
                    "PwmFanExtra1",
                    types::FanExtra1PwmMutexStrategy,
                    device::PwmFanExtra1::new(embassy_stm32::gpio::Output::new(
                        p.PC14, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::Low
                    ))
                );
                let fan_extra1_pwm_channel = hwa::HwiResource::new(());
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
                        Some(embassy_stm32::timer::simple_pwm::PwmPin::new(p.PA8, embassy_stm32::gpio::OutputType::PushPull)),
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
        // triggers the Z- end-stop (PC8)
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-probe")] {
                let probe_pwm = hwa::make_static_sync_controller!(
                    "PwmProbe",
                    types::ProbePwmMutexStrategy,
                    device::PwmProbe::new(
                        p.TIM1,
                        Some(embassy_stm32::timer::simple_pwm::PwmPin::new(p.PA8, embassy_stm32::gpio::OutputType::PushPull)),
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

        //let lcd_on = device::PsOnPin::new(p.PD13, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::Low);
        //let lcd_rst = device::PsOnPin::new(p.PC6, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::Low);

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
            #[cfg(feature = "with-spi")]
            spi: spi1,
            #[cfg(feature = "with-i2c")]
            i2c: compile_error!("with-i2c is not (yet) supported on this board"),
            #[cfg(feature = "with-sd-card")]
            sd_card_block_device,
            #[cfg(feature = "with-ps-on")]
            ps_on,
            #[cfg(feature = "with-eeprom")]
            eeprom,
            #[cfg(feature = "with-motion")]
            motion_pins,
            #[cfg(feature = "with-trinamic")]
            trinamic_uart,
            #[cfg(feature = "with-motion-broadcast")]
            motion_sender,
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
            #[cfg(feature = "with-chamber")]
            chamber_adc,
            #[cfg(feature = "with-chamber")]
            chamber_adc_pin,
            #[cfg(feature = "with-chamber")]
            chamber_pwm,
            #[cfg(feature = "with-chamber")]
            chamber_pwm_channel,
            #[cfg(all(feature = "with-hot-end", multi_extruder))]
            extra_hot_end_adc,
            #[cfg(all(feature = "with-hot-end", multi_extruder))]
            extra_hot_end_pwm,
            #[cfg(all(feature = "with-hot-end", multi_extruder))]
            extra_hot_end_pins,
            #[cfg(feature = "with-motion-broadcast")]
            high_priority_core: hwa::NoDevice,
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
                // A tick pended meanwhile would still fire once
                #[cfg(feature = "step-engine-dma")]
                cortex_m::peripheral::SCB::clear_pendst();
                #[cfg(not(feature = "step-engine-dma"))]
                hwa::info!("Ticker Paused");
            }

            fn resume_ticker() {
                unsafe {
                    let p = cortex_m::Peripherals::steal();
                    let mut syst = p.SYST;
                    #[cfg(feature = "step-engine-dma")]
                    syst.clear_current();
                    syst.enable_counter();
                    syst.enable_interrupt();
                }
                #[cfg(not(feature = "step-engine-dma"))]
                hwa::info!("Ticker Resumed");
            }

            /// With the step engine, the ticker only runs the watched plans (homing, probing) and
            /// stops when it has nothing to step: also from the step interrupt and from critical
            /// sections (pause and resume do not log then)
            #[cfg(feature = "step-engine-dma")]
            const TICKER_STOPS_WHEN_IDLE: bool = true;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion-broadcast")] {

            type HighPriorityCore = hwa::NoDevice;

            fn launch_high_priotity<S: 'static + Sized + Send>(_core: Self::HighPriorityCore, _token: embassy_executor::SpawnToken<S>) -> Result<(),()>
            {
                compile_error!("Provide me")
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
