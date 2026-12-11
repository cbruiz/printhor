//! Hardware Interface implementation for nucleo64-L476RG (STM32L476RG)
//!
//! https://github.com/embassy-rs/stm32-data-generated/blob/main/data/chips/STM32L476RG.json
//!
//! https://os.mbed.com/platforms/ST-Nucleo-L476RG/

use printhor_hwa_common as hwa;
use hwa::HwiContract;

mod device;
mod types;

pub(crate) mod io;

// The motion on its own core needs a second core: the STM32L476RG has one
#[cfg(feature = "with-motion-core")]
compile_error!("Nucleo-64 L476RG: `with-motion-core` needs a dual-core MCU and the STM32L476RG has a single core (only the SKR Pico implements it)");
#[cfg(feature = "with-eeprom")]
compile_error!("Nucleo-64 L476RG: the EEPROM (settings in the flash, M500) is not implemented on this board yet");

#[global_allocator]
static HEAP: embedded_alloc::LlffHeap = embedded_alloc::LlffHeap::empty();

/// The channel of the M117 messages (the display): `serial-usb`, `serial-port-1`, `serial-port-2` or
/// `internal` (no port). Overridable at build time with the `DISPLAY_CHANNEL` environment variable
#[const_env::env_item("DISPLAY_CHANNEL")]
const DISPLAY_CHANNEL: &str = "internal";

/// The channel of the M118 messages (the host): `serial-usb`, `serial-port-1`, `serial-port-2` or
/// `internal` (no port). Overridable at build time with the `HOST_CHANNEL` environment variable
#[cfg(feature = "with-serial-port-1")]
#[const_env::env_item("HOST_CHANNEL")]
const HOST_CHANNEL: &str = "serial-port-1";
/// The channel of the M118 messages (the host): `serial-usb`, `serial-port-1`, `serial-port-2` or
/// `internal` (no port). Overridable at build time with the `HOST_CHANNEL` environment variable
#[cfg(not(feature = "with-serial-port-1"))]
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
    const MACHINE_TYPE: &'static str = "NUCLEO64";
    const MACHINE_BOARD: &'static str = "NUCLEO64-L476RG+Arduino_CNC_Hat_v3.x";
    /// ARM Cortex M4F @80MHZ, 128kB SRAM, 1024kB Program
    const MACHINE_PROCESSOR: &'static str = "STM32L476RG";
    const PROCESSOR_SYS_CK_MHZ: u32 = 80_000_000;

    //#endregion

    //#region "Watchdog settings"

    #[const_env::env_item("WATCHDOG_TIMEOUT_US")]
    const WATCHDOG_TIMEOUT_US: u32 = 10_000_000;

    //#endregion

    //#region "Memory management/tracking settings"

    #[const_env::env_item("MAX_HEAP_SIZE_BYTES")]
    const MAX_HEAP_SIZE_BYTES: usize = 1024;

    #[const_env::env_item("MAX_EXPECTED_STATIC_ALLOC_BYTES")]
    const MAX_EXPECTED_STATIC_ALLOC_BYTES: usize = 8192;

    fn heap_current_size() -> usize {
        HEAP.used()
    }

    //#endregion

    //#region "Feature [with-motion] settings"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            cfg_if::cfg_if! {
                if #[cfg(feature = "with-motion-anthropomorphic-kinematics")] {

                    #[const_env::env_item("SPACE_UNIT_MAGNITUDE")]
                    const SPACE_UNIT_MAGNITUDE: &'static str = "º";

                    #[const_env::env_item("PHYSICAL_UNIT_MAGNITUDE")]
                    const PHYSICAL_UNIT_MAGNITUDE: &'static str = "º";

                    const DEFAULT_WORLD_SIZE_FU: hwa::math::TVector<hwa::math::Real> = const {
                        ANTHROPOMORFIC_WORLD_SIZE_WU
                    };

                    const DEFAULT_WORLD_CENTER_FU: hwa::math::TVector<hwa::math::Real> = const {
                        ANTHROPOMORFIC_WORLD_CENTER_FU
                    };

                    const DEFAULT_WORLD_ORIGIN_WU: hwa::math::TVector<hwa::math::Real> = const {
                       hwa::make_vector_real!(env = "DEFAULT_WORLD_ORIGIN_WU", all = 0.0)
                    };

                    fn project_to_space(&self, world_pos: &hwa::math::TVector<hwa::math::Real>) -> Result<hwa::math::TVector<hwa::math::Real>, ()> {
                        use hwa::kinematics::WorldToSpaceTransformer;
                        let traslated_world_pos = world_pos.clone() + ANTHROPOMORFIC_WORLD_CENTER_FU;
                        ANTHROPOMORFIC_TRANSFORMER.project_to_space(&(traslated_world_pos))
                    }

                    fn project_to_world(&self, space_pos: &hwa::math::TVector<hwa::math::Real>) -> Result<hwa::math::TVector<hwa::math::Real>, ()> {
                        use hwa::kinematics::WorldToSpaceTransformer;
                        ANTHROPOMORFIC_TRANSFORMER.project_to_world(&(*space_pos)).and_then(|pos|
                            Ok(pos - ANTHROPOMORFIC_WORLD_CENTER_FU)
                        )
                    }

                    /// Apply calculated max feed rate boundaries
                    #[const_env::env_item("CLAMP_MAX_FEED_RATE")]
                    const CLAMP_MAX_FEED_RATE: bool = false;

                    /// Default max speed in Physical Units / second
                    /// Reference: MG90S Analog Servo: 0.1s/60º @4.8Volt => 600.240096 º/seg
                    const DEFAULT_MAX_SPEED_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_SPEED_PS", all = 2400.0)
                    };
                    /// Default max speed in physical units by second
                    const DEFAULT_MAX_ACCEL_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_ACCEL_PS", all = 9600.0)
                    };
                    /// Default max speed in physical units by second
                    const DEFAULT_MAX_JERK_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_JERK_PS", all = 19200.0)
                    };
                    /// Default max speed in physical units by second
                    const DEFAULT_TRAVEL_SPEED_PS: hwa::math::Real = const {
                        hwa::make_real!(env = "DEFAULT_TRAVEL_SPEED_PS", 1200.0)
                    };

                    /// Default units per workspace unit
                    ///
                    /// Reference: MG90S Analog Servo and PCA9685 (12 bit counter).
                    ///
                    /// pwm count by angle is 1.1375, which is higher than unit, so we are just the finest we can
                    const DEFAULT_UNITS_PER_WU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_UNITS_PER_WU", all = 1.0)
                    };

                    /// Default micro-steps per axis
                    ///
                    /// Reference: MG90S Analog Servo: Dead-band width: 5 µs:
                    ///
                    /// With PCA9685, which has 12 bits counter, it's 0.005000 period secs per count. Much higher than dead-band width.
                    const DEFAULT_MICRO_STEPS_PER_AXIS: hwa::math::TVector<u16> = const {
                        hwa::make_vector!(env = "DEFAULT_MICRO_STEPS_PER_AXIS", all = 2)
                    };

                    #[const_env::env_item("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY")]
                    const MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY: u32 = 50;

                    /// At most one step per tick and axis: the clock must allow the max speed
                    /// (2400 º/s · 2 steps/º). With 100 Hz every servo was limited to 50 º/s
                    #[const_env::env_item("STEP_PLANNER_CLOCK_FREQUENCY")]
                    const STEP_PLANNER_CLOCK_FREQUENCY: u32 = 4_800;

                    #[const_env::env_item("SEGMENT_QUEUE_SIZE")]
                    const SEGMENT_QUEUE_SIZE: u8 = 10;

                    /// Freenove Quadruped Robot Kit (FNK0027/FNK0030): the femur and tibia servos of
                    /// the front-right (A B C) and back-left (I J K) legs are mounted mirrored
                    /// (jointDir = false in FNQR/src/FNQRBasic.cpp). The calibration of each servo
                    /// goes in SERVO_OFFSET (degrees, default 0)
                    const SERVO_DIRECTION: hwa::math::TVector<hwa::math::Real> = hwa::make_vector_real!(
                        env = "SERVO_DIRECTION",
                        x=1.0, y=1.0, z=1.0, a=1.0, b=-1.0, c=-1.0,
                        i=1.0, j=-1.0, k=-1.0, u=1.0, v=1.0, w=1.0
                    );

                }
                else if #[cfg(feature = "with-motion-delta-kinematics")] {
                    compile_error!("Work in progress");
                }
                else { // Implicitly Assume with-motion-cartessian-kinematic


                    const DEFAULT_WORLD_SIZE_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_WORLD_SIZE_FU", x=220.0, y=220.0, z=220.0, a=220.0, b=220.0, c=220.0)
                    };

                    const DEFAULT_WORLD_CENTER_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_WORLD_CENTER_FU", x=110.0, y=110.0, z=110.0, a=110.0, b=110.0, c=110.0)
                    };

                    /// The homing feed rates of the fixed step rates the homing takes without them
                    /// (2000 steps/s on X/Y and 1000 steps/s on Z, the slow approaches a quarter):
                    /// 100 steps/mm on X/Y and 20 steps/mm on Z
                    const HOMING_FEED_RATE_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "HOMING_FEED_RATE_PS", x=20.0, y=20.0, z=50.0)
                    };

                    const DEFAULT_MAX_SPEED_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_SPEED_PS", x=600.0, y=600.0, z=600.0, e=600.0, a=600.0, b=600.0, c=600.0)
                    };

                    const DEFAULT_MAX_ACCEL_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_ACCEL_PS", x=9800.0, y=9800.0, z=9800.0, e=9800.0, a=9800.0, b=9800.0, c=9800.0)
                    };

                    const DEFAULT_MAX_JERK_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_JERK_PS", x=19600.0, y=19600.0, z=9600.0, e=19600.0, a=19600.0, b=19600.0, c=19600.0)
                    };

                    const DEFAULT_TRAVEL_SPEED_PS: hwa::math::Real = const {
                        hwa::make_real!(env = "DEFAULT_TRAVEL_SPEED_PS", 600.0)
                    };

                    const DEFAULT_UNITS_PER_WU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_UNITS_PER_WU", x=50.0, y=50.0, z=50.0, e=50.0, a=50.0, b=50.0, c=50.0)
                    };


                    const DEFAULT_MICRO_STEPS_PER_AXIS: hwa::math::TVector<u16> = const {
                        hwa::make_vector!(env = "DEFAULT_MICRO_STEPS_PER_AXIS", x=8, y=8, z=8, e=4, a=8, b=8, c=8)
                    };

                    #[const_env::env_item("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY")]
                    const MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY: u32 = 100;

                    #[const_env::env_item("STEP_PLANNER_CLOCK_FREQUENCY")]
                    const STEP_PLANNER_CLOCK_FREQUENCY: u32 = 100_000;

                    #[const_env::env_item("SEGMENT_QUEUE_SIZE")]
                    const SEGMENT_QUEUE_SIZE: u8 = 10;

                }
            }
        }
    }

    //#endregion

    //#region "Constant settings for with-hot-end feature [...]"

    cfg_if::cfg_if! {
        if #[cfg(feature="with-hot-end")] {

            #[const_env::env_item("HOT_END_ADC_V_REF_DEFAULT_MV")]
            const HOT_END_ADC_V_REF_DEFAULT_MV: u16 = 3300;

            #[const_env::env_item("HOT_END_ADC_V_REF_DEFAULT_SAMPLE")]
            const HOT_END_ADC_V_REF_DEFAULT_SAMPLE: u16 = 4095;

            #[const_env::env_item("HOT_END_THERM_BETA")]
            const HOT_END_THERM_BETA: f32 = 3950.0;

            #[const_env::env_item("HOT_END_THERM_NOMINAL_RESISTANCE")]
            const HOT_END_THERM_NOMINAL_RESISTANCE: f32 = 100000.0;

            #[const_env::env_item("HOT_END_THERM_PULL_UP_RESISTANCE")]
            const HOT_END_THERM_PULL_UP_RESISTANCE: f32 = 4685.0;
        }
    }
    cfg_if::cfg_if! {
        if #[cfg(feature="with-hot-bed")] {

            #[const_env::env_item("HOT_BED_ADC_V_REF_DEFAULT_MV")]
            const HOT_BED_ADC_V_REF_DEFAULT_MV: u16 = 3300;

            #[const_env::env_item("HOT_BED_ADC_V_REF_DEFAULT_SAMPLE")]
            const HOT_BED_ADC_V_REF_DEFAULT_SAMPLE: u16 = 4095;

            #[const_env::env_item("HOT_BED_THERM_BETA")]
            const HOT_BED_THERM_BETA: f32 = 3950.0;

            #[const_env::env_item("HOT_BED_THERM_NOMINAL_RESISTANCE")]
            const HOT_BED_THERM_NOMINAL_RESISTANCE: f32 = 100000.0;

            #[const_env::env_item("HOT_BED_THERM_PULL_UP_RESISTANCE")]
            const HOT_BED_THERM_PULL_UP_RESISTANCE: f32 = 4685.0;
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
            compile_error!("not implemented");
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-serial-port-1")] {

            #[const_env::env_item("SERIAL_PORT1_BAUD_RATE")]
            const SERIAL_PORT1_BAUD_RATE: u32 = 115200;
            #[const_env::env_item("SERIAL_PORT1_RX_BUFFER_SIZE")]
            const SERIAL_PORT1_RX_BUFFER_SIZE: usize = 512;

            type SerialPort1Tx = types::SerialPort1TxMutexStrategy;
            type SerialPort1Rx = device::SerialPort1Rx;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-serial-port-2")] {
            #[const_env::env_item("SERIAL_PORT2_BAUD_RATE")]
            const SERIAL_PORT2_BAUD_RATE: u32 = 115200;
            #[const_env::env_item("SERIAL_PORT2_RX_BUFFER_SIZE")]
            const SERIAL_PORT2_RX_BUFFER_SIZE: usize = 512;

            type SerialPort2Tx = types::SerialPort2TxMutexStrategy;
            type SerialPort2Rx = device::SerialPort2Rx;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-spi")] {
            #[const_env::env_item("SPI_FREQUENCY")]
            const SPI_FREQUENCY: u32 = 20_000_000;
            type SpiController = types::Spi1MutexStrategyType;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-i2c")] {
            #[const_env::env_item("I2C_FREQUENCY")]
            const I2C_FREQUENCY: u32 = 500_000;
            type I2cMotionMutexStrategy = types::I2cMutexStrategyType;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            type StepActuatorMutexStrategy = types::StepActuatorMuxtexStrategy;
            type StepActuator = device::StepActuator;
        }
    }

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

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-trinamic")] {
            #[const_env::env_item("TRINAMIC_UART_BAUD_RATE")]
            const TRINAMIC_UART_BAUD_RATE: u32 = 4096;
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

        //#region "RCC"
        let config = {
            let mut config = embassy_stm32::Config::default();

            cfg_if::cfg_if! {
                if #[cfg(feature="hse-stlink-mco")] {

                    config.rcc.sys = embassy_stm32::rcc::Sysclk::PLL1_R;

                    config.rcc.hsi = false;
                    config.rcc.hse = Some(
                        embassy_stm32::rcc::Hse {
                            mode: embassy_stm32::rcc::HseMode::Bypass,
                            freq: embassy_stm32::time::Hertz(8_000_000),
                        }
                    );
                    config.rcc.msi = None;
                    config.rcc.pll = Some(embassy_stm32::rcc::Pll {
                        source: embassy_stm32::rcc::PllSource::HSE, // HSE: 8Mhz
                        prediv: embassy_stm32::rcc::PllPreDiv::DIV1,
                        mul: embassy_stm32::rcc::PllMul::MUL20,
                        divp: Some(embassy_stm32::rcc::PllPDiv::DIV7), // PLLP 22.85Mhz (8 / 1 * 20 / 7)
                        divr: Some(embassy_stm32::rcc::PllRDiv::DIV2), // PLL1_R 80Mhz (8 / 1 * 20 / 2)
                        divq: Some(embassy_stm32::rcc::PllQDiv::DIV2), // PLLQ 80Mhz (8 / 1 * 20 / 2)
                    });
                    config.rcc.pllsai1 = Some(embassy_stm32::rcc::Pll {
                        source: embassy_stm32::rcc::PllSource::HSE, // HSE: 8Mhz
                        prediv: embassy_stm32::rcc::PllPreDiv::DIV1,
                        mul: embassy_stm32::rcc::PllMul::MUL12,
                        divp: Some(embassy_stm32::rcc::PllPDiv::DIV7), // PLLSAl1P 13.71Mhz (8 / 1 * 12 / 7)
                        divr: Some(embassy_stm32::rcc::PllRDiv::DIV2), // PLLSAl1R 48Mhz (8 / 1 * 12 / 2)
                        divq: Some(embassy_stm32::rcc::PllQDiv::DIV2), // PLLSAl1Q 48Mhz (8 / 1 * 12 / 2)
                    });

                    config.rcc.mux.clk48sel = embassy_stm32::rcc::mux::Clk48sel::PLLSAI1_Q;
                    config.rcc.ahb_pre = embassy_stm32::rcc::AHBPrescaler::DIV1;
                    config.rcc.apb1_pre = embassy_stm32::rcc::APBPrescaler::DIV1;
                    config.rcc.apb2_pre = embassy_stm32::rcc::APBPrescaler::DIV1;
                    cfg_if::cfg_if! {
                        if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed"))] {
                            config.rcc.mux.adcsel = embassy_stm32::rcc::mux::Adcsel::SYS;
                        }
                    }
                }
                else {
                    config.rcc.sys = embassy_stm32::rcc::Sysclk::PLL1_R;

                    config.rcc.hsi = true;
                    config.rcc.hse = None;
                    config.rcc.msi = Some(embassy_stm32::rcc::MSIRange::RANGE16M);
                    config.rcc.pll = Some(embassy_stm32::rcc::Pll {
                        source: embassy_stm32::rcc::PllSource::HSI, // HSI: 16Mhz
                        prediv: embassy_stm32::rcc::PllPreDiv::DIV2,
                        mul: embassy_stm32::rcc::PllMul::MUL20,
                        divp: Some(embassy_stm32::rcc::PllPDiv::DIV7), // PLLP 22.85Mhz (16 / 2 * 20 / 7)
                        divr: Some(embassy_stm32::rcc::PllRDiv::DIV2), // PLL1_R 80Mhz (16 / 2 * 20 / 2)
                        divq: Some(embassy_stm32::rcc::PllQDiv::DIV2), // PLLQ 80Mhz (16 / 2 * 20 / 2)
                    });
                    config.rcc.pllsai1 = Some(embassy_stm32::rcc::Pll {
                        source: embassy_stm32::rcc::PllSource::HSI, // HSI: 16Mhz
                        prediv: embassy_stm32::rcc::PllPreDiv::DIV2,
                        mul: embassy_stm32::rcc::PllMul::MUL12,
                        divp: Some(embassy_stm32::rcc::PllPDiv::DIV7), // PLLSAl1P 13.71Mhz (16 / 2 * 12 / 7)
                        divr: Some(embassy_stm32::rcc::PllRDiv::DIV2), // PLLSAl1R 48Mhz (16 / 2 * 12 / 2)
                        divq: Some(embassy_stm32::rcc::PllQDiv::DIV2), // PLLSAl1Q 48Mhz (16 / 2 * 12 / 2)
                    });

                    //config.rcc.mux.clk48sel = embassy_stm32::rcc::mux::Clk48sel::PLLSAI1_Q;
                    config.rcc.ahb_pre = embassy_stm32::rcc::AHBPrescaler::DIV1;
                    config.rcc.apb1_pre = embassy_stm32::rcc::APBPrescaler::DIV1;
                    config.rcc.apb2_pre = embassy_stm32::rcc::APBPrescaler::DIV1;
                    cfg_if::cfg_if! {
                        if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed"))] {
                            config.rcc.mux.adcsel = embassy_stm32::rcc::mux::Adcsel::SYS;
                        }
                    }
                }
            }

            config
        };

        //#endregion
        hwa::info!("embassy init...");
        let p = embassy_stm32::init(config);
        hwa::info!("embassy init done");

        //#region "with-serial-port-1"

        cfg_if::cfg_if! {
            if #[cfg(all(feature = "with-serial-port-1"))] {

                embassy_stm32::bind_interrupts!(struct SerialPort1IRQs {
                    USART2 => embassy_stm32::usart::InterruptHandler<embassy_stm32::peripherals::USART2>;
                    DMA1_CHANNEL7 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH7>;
                    DMA1_CHANNEL6 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH6>;
                });

                {
                    use embassy_stm32::interrupt::InterruptExt;
                    embassy_stm32::interrupt::USART2.set_priority(embassy_stm32::interrupt::Priority::P3);
                    embassy_stm32::interrupt::DMA1_CHANNEL7.set_priority(embassy_stm32::interrupt::Priority::P3);
                    embassy_stm32::interrupt::DMA1_CHANNEL6.set_priority(embassy_stm32::interrupt::Priority::P3);
                }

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
                    p.USART2,
                    p.PA3, p.PA2,
                    p.DMA1_CH7, p.DMA1_CH6,
                    SerialPort1IRQs, cfg,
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

        //#region "with-serial-port-2"

        cfg_if::cfg_if! {
            if #[cfg(all(feature = "with-serial-port-2"))] {
                let serial_port_2_tx = compile_error!("Not (yet) implemented");
                let serial_port_2_rx_stream = compile_error!("Not (yet) implemented");
            }
        }

        //#endregion
        
        //#region "with-trinamic"

        #[cfg(all(feature = "with-trinamic"))]
        let trinamic_uart = {
            compile_error!("with-trinamic is not supported on this board")
        };
        
        //#endregion

        //#region "with-spi"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-spi")] {
                embassy_stm32::bind_interrupts!(struct SpiIrqs {
                    DMA2_CHANNEL2 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA2_CH2>;
                    DMA2_CHANNEL1 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA2_CH1>;
                });
                let mut cfg = embassy_stm32::spi::Config::default();
                cfg.frequency = embassy_stm32::time::Hertz(Self::SPI_FREQUENCY);

                let spi = hwa::make_static_async_controller!(
                    "SPI3",
                    types::Spi1MutexStrategyType,
                    device::Spi::new(
                        p.SPI3, p.PC10, p.PC12, p.PC11, p.DMA2_CH2, p.DMA2_CH1, SpiIrqs, cfg,
                    )
                );
                hwa::debug!("SPI done");
            }
        }
        
        //#endregion

        //#region "with-sd-card"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-sd-card")] {
                cfg_if::cfg_if! {
                    if #[cfg(feature = "with-spi")] {
                        let sd_card_device = spi.clone();
                    }
                    else {
                        compile_error!("with-sd-card requires with-spi in this board");
                    }
                }
            }
        }
        
        //#endregion

        //#region "with-motion"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-motion")] {
                let motion_pins = device::StepActuator {
                    all_enable_pin: embassy_stm32::gpio::Output::new(p.PA9, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(feature = "with-endstops")]
                    x_endstop_pin: embassy_stm32::gpio::Input::new(p.PC7, embassy_stm32::gpio::Pull::Down),
                    #[cfg(feature = "with-endstops")]
                    y_endstop_pin: embassy_stm32::gpio::Input::new(p.PB6, embassy_stm32::gpio::Pull::Down),
                    #[cfg(feature = "with-endstops")]
                    z_endstop_pin: embassy_stm32::gpio::Input::new(p.PA7, embassy_stm32::gpio::Pull::Down),
                    x_step_pin: embassy_stm32::gpio::Output::new(p.PA10, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    y_step_pin: embassy_stm32::gpio::Output::new(p.PB3, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    z_step_pin: embassy_stm32::gpio::Output::new(p.PB5, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    x_dir_pin: embassy_stm32::gpio::Output::new(p.PB4, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    y_dir_pin: embassy_stm32::gpio::Output::new(p.PB10, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    z_dir_pin: embassy_stm32::gpio::Output::new(p.PA8, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                };
                cfg_if::cfg_if! {
                    if #[cfg(any(feature = "with-i2c", feature = "with-motion-broadcast"))] {

                        // embassy-stm32 0.6: the DMA channels bind their interrupts too
                        embassy_stm32::bind_interrupts!(struct I2C1Irqs {
                            I2C1_EV => embassy_stm32::i2c::EventInterruptHandler<embassy_stm32::peripherals::I2C1>;
                            I2C1_ER => embassy_stm32::i2c::ErrorInterruptHandler<embassy_stm32::peripherals::I2C1>;
                            DMA2_CHANNEL7 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA2_CH7>;
                            DMA2_CHANNEL6 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA2_CH6>;
                        });

                        let mut i2c_conf = embassy_stm32::i2c::Config::default();
                        i2c_conf.frequency = embassy_stm32::time::hz(Self::I2C_FREQUENCY);
                        i2c_conf.timeout = embassy_time::Duration::from_millis(20);

                        let i2c = hwa::make_static_async_controller!(
                            "I2C1",
                            types::I2cMutexStrategyType,

                            io::MotionI2c::new(embassy_stm32::i2c::I2c::new(
                                p.I2C1,
                                // SCL
                                p.PB8,
                                // SDA
                                p.PB9,
                                // TX (I2C1_TX: DMA2 channel 7), RX (I2C1_RX: DMA2 channel 6). DMA1 6/7
                                // are taken by USART2
                                p.DMA2_CH7,
                                p.DMA2_CH6,
                                I2C1Irqs,
                                i2c_conf,
                            )).await
                        );
                    }
                }
                hwa::debug!("motion_driver done");
            }
        }
        
        //#endregion

        //#region "with-fan-layer"

        cfg_if::cfg_if!{
            if #[cfg(feature = "with-fan-layer")] {
                let fan_layer_pwm = hwa::make_static_sync_controller!(
                    "PwmFanLayer",
                    types::FanLayerPwmMutexStrategy,
                    device::PwmFanLayer::new(
                        p.TIM2,
                        Some(embassy_stm32::timer::simple_pwm::PwmPin::new(
                            p.PA15,
                            embassy_stm32::gpio::OutputType::PushPull,
                        )),
                        None,
                        None,
                        None,
                        embassy_stm32::time::hz(5_000),
                        embassy_stm32::timer::low_level::CountingMode::CenterAlignedBothInterrupts,
                    )
                );
                let fan_layer_pwm_channel = hwa::HwiResource::new(embassy_stm32::timer::Channel::Ch1);
            }
        }
        
        //#endregion

        //#region "with-ps-on"

        #[cfg(feature = "with-ps-on")]
        let ps_on = hwa::make_static_sync_controller!(
            "PSOn",
            types::PSOnMutexStrategy,
            device::PsOnPin::new(p.PA4, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::Low)
        );
        
        //#endregion

        //#region "with-probe"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-probe")] {
                let probe_pwm = hwa::make_static_sync_controller!(
                    "ProbeController",
                    types::ProbePwmMutexStrategy,
                    device::PwmProbe::new(
                        p.TIM3,
                        None,
                        None,
                        Some(embassy_stm32::timer::simple_pwm::PwmPin::new(
                            p.PC8,
                            embassy_stm32::gpio::OutputType::PushPull,
                        )),
                        None,
                        embassy_stm32::time::hz(50),
                        embassy_stm32::timer::low_level::CountingMode::CenterAlignedBothInterrupts,
                    ),
                );
                let probe_pwm_channel = hwa::HwiResource::new(embassy_stm32::timer::Channel::Ch3);
            }
        }
        
        //#endregion

        //#region "with-laser-or-spindle"
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-laser-or-spindle")] {
                let laser_pwm_device = device::PwmLaser::new(
                    p.TIM8,
                    None,
                    None,
                    None,
                    Some(embassy_stm32::timer::simple_pwm::PwmPin::new(p.PC9, embassy_stm32::gpio::OutputType::PushPull)),
                    embassy_stm32::time::hz(5_000),
                    embassy_stm32::timer::low_level::CountingMode::CenterAlignedBothInterrupts,
                );

                let laser_pwm = hwa::make_static_sync_controller!(
                    "LaserController",
                    types::LaserPwmMutexStrategy,
                    laser_pwm_device
                );

                let laser_pwm_channel = hwa::HwiResource::new(embassy_stm32::timer::Channel::Ch4);
            }
        }

        // The coolant enable of the CNC shield (A3: PB0, GRBL's): on with M7/M8, off with M9
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-coolant")] {
                let coolant_pwm = hwa::make_static_sync_controller!(
                    "PwmCoolant",
                    types::CoolantPwmMutexStrategy,
                    device::PwmCoolant::new(embassy_stm32::gpio::Output::new(
                        p.PB0, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::Low
                    ))
                );
                let coolant_pwm_channel = hwa::HwiResource::new(());
            }
        }
        
        //#endregion

        //#region "with-fan-extra-1"
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-fan-extra-1")] {
                compile_error!("Not implemented");
            }
        }
        
        //#endregion

        //#region "with-hot-end or hot bed"

        cfg_if::cfg_if!{
            if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed"))] {
                use embassy_stm32::adc::AdcChannel;
                let hotend_hotbed_adc = hwa::make_static_async_controller!(
                    "AdcHotendHotbedController",
                    types::HotEndHotBedAdcMutexStrategy,
                    device::HotEndHotBedAdc::new(p.ADC1, p.DMA1_CH1)
                );
                let hotend_hotbed_pwm = hwa::make_static_sync_controller!(
                    "PwmHotendHotbedController",
                    types::HotEndHotBedPwmMutexStrategy,
                    device::HotEndHotBedPwm::new(
                        p.TIM15,
                        Some(embassy_stm32::timer::simple_pwm::PwmPin::new(
                            p.PB14,
                            embassy_stm32::gpio::OutputType::PushPull,
                        )),
                        Some(embassy_stm32::timer::simple_pwm::PwmPin::new(
                            p.PB15,
                            embassy_stm32::gpio::OutputType::PushPull,
                        )),
                        None,
                        None,
                        embassy_stm32::time::hz(5_000),
                        embassy_stm32::timer::low_level::CountingMode::CenterAlignedBothInterrupts,
                    ),
                );
            }
        }
        
        //#endregion

        //#region "with-hot-end"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-hot-end")] {
                let hot_end_adc = hotend_hotbed_adc.clone();
                let hot_end_adc_pin = hwa::HwiResource::new(
                    p.PC2.degrade_adc()
                );
                let hot_end_pwm= hotend_hotbed_pwm.clone();
                let hot_end_pwm_channel = hwa::HwiResource::new(embassy_stm32::timer::Channel::Ch1);
            }
        }
        //#endregion

        //#region "with-hot-bed"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-hot-bed")] {
                let hot_bed_adc = hotend_hotbed_adc.clone();
                let hot_bed_adc_pin = hwa::HwiResource::new(
                    p.PC3.degrade_adc()
                );
                let hot_bed_pwm= hotend_hotbed_pwm.clone();
                let hot_bed_pwm_channel = hwa::HwiResource::new(embassy_stm32::timer::Channel::Ch2);
            }
        }

        //#endregion

        // Return the HWI Context with HWI peripherals and controllers
        
        hwa::HwiContext {
            sys_watch_dog : hwa::make_static_async_controller!(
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
            spi,
            #[cfg(feature = "with-i2c")]
            i2c: i2c.clone(),
            #[cfg(feature = "with-ps-on")]
            ps_on,
            #[cfg(feature = "with-motion")]
            motion_pins,
            #[cfg(feature = "with-motion-broadcast")]
            motion_sender: i2c,
            #[cfg(feature = "with-probe")]
            probe_pwm,
            #[cfg(feature = "with-probe")]
            probe_pwm_channel,
            #[cfg(feature = "with-laser-or-spindle")]
            laser_pwm,
            #[cfg(feature = "with-laser-or-spindle")]
            laser_pwm_channel,
            #[cfg(feature = "with-coolant")]
            coolant_pwm,
            #[cfg(feature = "with-coolant")]
            coolant_pwm_channel,
            #[cfg(feature = "with-fan-layer")]
            fan_layer_pwm,
            #[cfg(feature = "with-fan-layer")]
            fan_layer_pwm_channel,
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
        // TODO: Thinking it's causing issues
        //cortex_m::interrupt::free(|_| f())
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
                hwa::debug!("Ticker Paused");
            }

            fn resume_ticker() {
                hwa::debug!("Ticker Resumed");
                unsafe {
                    let p = cortex_m::Peripherals::steal();
                    let mut syst = p.SYST;
                    syst.enable_interrupt();
                    syst.enable_counter();
                }
                hwa::debug!("Ticker Resumed");
            }
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion-broadcast")] {

            type HighPriorityCore = hwa::NoDevice;

            fn launch_high_priotity<S: 'static + Sized + Send>(_core: Self::HighPriorityCore, _token: embassy_executor::SpawnToken<S>) -> Result<(),()>
            {
                pub static EXECUTOR_HIGH: embassy_executor::InterruptExecutor = embassy_executor::InterruptExecutor::new();

                #[interrupt]
                unsafe fn RTC_ALARM() {
                    unsafe { EXECUTOR_HIGH.on_interrupt() }
                }

                use embassy_stm32::interrupt;
                use embassy_stm32::interrupt::InterruptExt;
                interrupt::RTC_ALARM.set_priority(interrupt::Priority::P2);

                let spawner = EXECUTOR_HIGH.start(interrupt::RTC_ALARM);
                spawner.spawn(_token);
                Ok(())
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

cfg_if::cfg_if! {
    if #[cfg(feature = "with-motion-anthropomorphic-kinematics")] {

        cfg_if::cfg_if! {
            if #[cfg(any(feature = "with-x-axis", feature = "with-y-axis", feature = "with-z-axis"))] {
                // If ANY OF x, y, z is set...
                cfg_if::cfg_if! {
                    if #[cfg(not(all(feature = "with-x-axis", feature = "with-y-axis", feature = "with-z-axis")))] {
                        // ALL x, y, z must be set...
                        compile_error!("with-motion-anthropomorphic-kinematics requires all (x, y, z) axes if any of them is set");
                    }
                }
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(any(feature = "with-a-axis", feature = "with-b-axis", feature = "with-c-axis"))] {
                // If ANY OF a, b, c is set...
                cfg_if::cfg_if! {
                    if #[cfg(not(all(feature = "with-a-axis", feature = "with-b-axis", feature = "with-c-axis")))] {
                        // ALL a, c, c must be set...
                        compile_error!("with-motion-anthropomorphic-kinematics requires all (a, b, c) axes if any of them is set");
                    }
                }
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(any(feature = "with-i-axis", feature = "with-j-axis", feature = "with-k-axis"))] {
                // If ANY OF i, j, k is set...
                cfg_if::cfg_if! {
                    if #[cfg(not(all(feature = "with-i-axis", feature = "with-j-axis", feature = "with-k-axis")))] {
                        // ALL i, j, k must be set...
                        compile_error!("with-motion-anthropomorphic-kinematics requires all (i, j, k) axes if any of them is set");
                    }
                }
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(any(feature = "with-u-axis", feature = "with-v-axis", feature = "with-w-axis"))] {
                // If ANY OF u, v, w is set...
                cfg_if::cfg_if! {
                    if #[cfg(not(all(feature = "with-u-axis", feature = "with-v-axis", feature = "with-w-axis")))] {
                        // ALL u, v, w must be set...
                        compile_error!("with-motion-anthropomorphic-kinematics requires all (u, v, w) axes if any of them is set");
                    }
                }
            }
        }

        const ANTHROPOMORFIC_WORLD_CENTER_FU: hwa::math::TVector<hwa::math::Real> = hwa::make_vector_real!(
            env = "DEFAULT_WORLD_CENTER_FU",
            x=55.8614311, y=55.8614311, z=0.0,
            a=55.8614311, b=55.8614311, c=0.0,
            i=55.8614311, j=55.8614311, k=0.0,
            u=55.8614311, v=55.8614311, w=0.0
        );

        /// The servos of the I2C broadcast (`io::MotionI2c`): only with I2C
        #[cfg(feature = "with-i2c")]
        pub(crate) const ANTHROPOMORFIC_SPACE_CALIBRATION: hwa::math::TVector<hwa::math::Real> = hwa::make_vector_real!(
            x=0.0, y=10.0, z=10.0,
            a=0.0, b=-15.0, c=40.0,
            i=0.0, j=0.0, k=0.0,
            u=0.0, v=0.0, w=0.0
        );
        /// The servos of the I2C broadcast (`io::MotionI2c`): only with I2C
        #[cfg(feature = "with-i2c")]
        pub(crate) const ANTHROPOMORFIC_SPACE_DIR: hwa::math::TVector<hwa::math::Real> = hwa::make_vector_real!(
            x=1.0, y=-1.0, z=1.0,
            a=1.0, b=1.0, c=-1.0,
            i=1.0, j=1.0, k=-1.0,
            u=1.0, v=-1.0, w=1.0
        );

        const ANTHROPOMORFIC_WORLD_SIZE_WU: hwa::math::TVector<hwa::math::Real> = hwa::make_vector_real!(
            env = "DEFAULT_WORLD_SIZE_FU",
            x=250.0, y=250.0, z=140.0,
            a=250.0, b=250.0, c=140.0,
            i=250.0, j=250.0, k=140.0,
            u=250.0, v=250.0, w=140.0,
        );

        pub(crate) const ANTHROPOMORFIC_TRANSFORMER: hwa::kinematics::anthropomorphic_3dof::Quadruped =
            hwa::kinematics::anthropomorphic_3dof::Quadruped::new(
                #[cfg(all(feature = "with-x-axis", feature = "with-y-axis", feature = "with-z-axis"))]
                hwa::kinematics::anthropomorphic_3dof::SingleActuator::new(
                    hwa::make_real!(70.0),
                    hwa::make_real!(24.0),
                    hwa::make_real!(55.0),
                    hwa::make_real!(70.0),
                    // Initial theta
                    hwa::make_real!(45.0),
                    // Initial phi
                    hwa::make_real!(0.0),
                    // Initial psi
                    hwa::make_real!(90.0),
                    hwa::CoordSel::X, hwa::CoordSel::Y, hwa::CoordSel::Z,
                    hwa::CoordSel::X, hwa::CoordSel::Y, hwa::CoordSel::Z,
                ),
            #[cfg(all(feature = "with-a-axis", feature = "with-b-axis", feature = "with-c-axis"))]
                hwa::kinematics::anthropomorphic_3dof::SingleActuator::new(
                    hwa::make_real!(70.0),
                    hwa::make_real!(24.0),
                    hwa::make_real!(55.0),
                    hwa::make_real!(70.0),
                    // Initial theta
                    hwa::make_real!(45.0),
                    // Initial phi
                    hwa::make_real!(0.0),
                    // Initial psi
                    hwa::make_real!(90.0),
                    hwa::CoordSel::A, hwa::CoordSel::B, hwa::CoordSel::C,
                    hwa::CoordSel::A, hwa::CoordSel::B, hwa::CoordSel::C,
                ),
                #[cfg(all(feature = "with-i-axis", feature = "with-j-axis", feature = "with-k-axis"))]
                hwa::kinematics::anthropomorphic_3dof::SingleActuator::new(
                    hwa::make_real!(70.0),
                    hwa::make_real!(24.0),
                    hwa::make_real!(55.0),
                    hwa::make_real!(70.0),
                    // Initial theta
                    hwa::make_real!(45.0),
                    // Initial phi
                    hwa::make_real!(0.0),
                    // Initial psi
                    hwa::make_real!(90.0),
                    hwa::CoordSel::I, hwa::CoordSel::J, hwa::CoordSel::K,
                    hwa::CoordSel::I, hwa::CoordSel::J, hwa::CoordSel::K,
                ),
                #[cfg(all(feature = "with-u-axis", feature = "with-v-axis", feature = "with-w-axis"))]
                hwa::kinematics::anthropomorphic_3dof::SingleActuator::new(
                    hwa::make_real!(70.0),
                    hwa::make_real!(24.0),
                    hwa::make_real!(55.0),
                    hwa::make_real!(70.0),
                    // Initial theta
                    hwa::make_real!(45.0),
                    // Initial phi
                    hwa::make_real!(0.0),
                    // Initial psi
                    hwa::make_real!(90.0),
                    hwa::CoordSel::U, hwa::CoordSel::V, hwa::CoordSel::W,
                    hwa::CoordSel::U, hwa::CoordSel::V, hwa::CoordSel::W,
                ),
            );
    }
}