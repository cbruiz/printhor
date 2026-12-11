///  Native board implementation. For debugging/simulation purposes
use printhor_hwa_common as hwa;
use hwa::HwiContext;
use sysinfo;

pub mod device;

pub mod mocked_peripherals;

/// The Unix socket that simulates the USB serial port: a host connects to it as a client.
#[cfg(feature = "with-serial-usb")]
pub const USB_SOCKET_PATH: &str = "/tmp/printhor.sock";

/// A process-wide replacement of [`USB_SOCKET_PATH`], set before the board setup.
#[cfg(feature = "with-serial-usb")]
static USB_SOCKET_OVERRIDE: std::sync::OnceLock<String> = std::sync::OnceLock::new();

/// The Unix socket the simulator listens on: [`USB_SOCKET_PATH`] unless it was replaced for this
/// process (see `test_hooks::use_private_usb_socket`).
#[cfg(feature = "with-serial-usb")]
pub fn usb_socket_path() -> &'static str {
    USB_SOCKET_OVERRIDE.get().map(String::as_str).unwrap_or(USB_SOCKET_PATH)
}

/// Replaces [`USB_SOCKET_PATH`] for this process. Only the first call has effect.
#[cfg(all(feature = "with-serial-usb", feature = "with-serial-port-1"))]
pub(crate) fn set_usb_socket_path(path: String) -> &'static str {
    USB_SOCKET_OVERRIDE.get_or_init(|| path).as_str()
}
mod types;

pub struct Contract;
impl hwa::HwiContract for Contract {

    //#region "Board specific constants"

    /// Machine name reported to hosts and displays (M115 `MACHINE_TYPE`). Overridable at build
    /// time with the `MACHINE_TYPE` environment variable (see `.cargo/config.toml`)
    #[const_env::env_item("MACHINE_TYPE")]
    const MACHINE_TYPE: &'static str = "Simulator/debugger";
    const MACHINE_BOARD: &'static str = "PC";
    const MACHINE_PROCESSOR: &'static str = std::env::consts::ARCH;

    #[const_env::env_item("PROCESSOR_SYS_CK_MHZ")]
    const PROCESSOR_SYS_CK_MHZ: u32 = 1_000_000_000;

    /// The target [hwa::CommChannel] for M117 (display)
    const DISPLAY_CHANNEL: hwa::CommChannel = hwa::CommChannel::Internal;

    /// The target [hwa::CommChannel] for M118 (host): the simulated serial port 1, the internal
    /// channel without it
    #[cfg(feature = "with-serial-port-1")]
    const HOST_CHANNEL: hwa::CommChannel = hwa::CommChannel::SerialPort1;
    #[cfg(not(feature = "with-serial-port-1"))]
    const HOST_CHANNEL: hwa::CommChannel = hwa::CommChannel::Internal;

    //#endregion

    //#region "Watchdog settings"

    #[const_env::env_item("WATCHDOG_TIMEOUT_US")]
    const WATCHDOG_TIMEOUT_US: u32 = 10_000_000;

    //#endregion

    /// The simulator drives up to four extruders (E motors and hot-ends): see `NUM_EXTRUDERS`
    #[cfg(feature = "with-e-axis")]
    const MAX_EXTRUDERS: usize = crate::simulation::MAX_EXTRUDERS;

    //#region "Memory management/tracking settings"

    #[const_env::env_item("MAX_HEAP_SIZE_BYTES")]
    const MAX_HEAP_SIZE_BYTES: usize = 0;

    #[const_env::env_item("MAX_EXPECTED_STATIC_ALLOC_BYTES")]
    const MAX_EXPECTED_STATIC_ALLOC_BYTES: usize = 32768;

    fn heap_current_size() -> usize {
        // sysinfo >= 0.40: constructors are fallible. Only the current process is refreshed
        // (a full `new_all()` + `refresh_all()` scans every process of the host).
        let Ok(pid) = sysinfo::get_current_pid() else { return 0 };
        let Ok(mut system) = sysinfo::System::new() else { return 0 };
        system.refresh_processes(sysinfo::ProcessesToUpdate::Some(&[pid]), true);
        system.process(pid).map(|p| p.memory() as usize).unwrap_or(0)
    }

    //#endregion

    //#region "Feature [with-motion] settings"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            /// The homing moves of the simulator run 20 times faster than on a real machine: tests
            /// do not wait for them (see [crate::simulation] for the simulated end-stops)
            #[const_env::env_item("HOMING_STEP_FREQUENCY_SCALE")]
            const HOMING_STEP_FREQUENCY_SCALE: u64 = 20;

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
                        ANTHROPOMORFIC_TRANSFORMER.project_to_space(&traslated_world_pos)
                    }

                    fn project_to_world(&self, space_pos: &hwa::math::TVector<hwa::math::Real>) -> Result<hwa::math::TVector<hwa::math::Real>, ()> {
                        use hwa::kinematics::WorldToSpaceTransformer;
                        ANTHROPOMORFIC_TRANSFORMER.project_to_world(space_pos).and_then(|pos|
                            Ok(pos - ANTHROPOMORFIC_WORLD_CENTER_FU)
                        )
                    }

                    fn clamp_to_workspace(&self, world_pos: &hwa::math::TVector<hwa::math::Real>) -> hwa::math::TVector<hwa::math::Real> {
                        use hwa::kinematics::WorldToSpaceTransformer;
                        let traslated_world_pos = world_pos.clone() + ANTHROPOMORFIC_WORLD_CENTER_FU;
                        let clamped = ANTHROPOMORFIC_TRANSFORMER.clamp_to_workspace(&traslated_world_pos);
                        if clamped == traslated_world_pos {
                            // Reachable: return the input untouched ((x + c) − c ≠ x in floating point)
                            *world_pos
                        } else {
                            clamped - ANTHROPOMORFIC_WORLD_CENTER_FU
                        }
                    }
                    
                    /// Apply calculated max feed rate boundaries
                    #[const_env::env_item("CLAMP_MAX_FEED_RATE")]
                    const CLAMP_MAX_FEED_RATE: bool = false;

                    /// Default max speed in Physical Units / second
                    /// Reference: MG90S Analog Servo: 0.1s/60º @4.8Volt => 600.240096 º/seg
                    const DEFAULT_MAX_SPEED_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_SPEED_PS", all = 500.0)
                    };
                    /// Default max speed in physical units by second
                    const DEFAULT_MAX_ACCEL_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_ACCEL_PS", all = 1200.0)
                    };
                    /// Default max speed in physical units by second
                    const DEFAULT_MAX_JERK_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_JERK_PS", all = 2400.0)
                    };
                    /// Default max speed in physical units by second
                    const DEFAULT_TRAVEL_SPEED_PS: hwa::math::Real = const {
                        hwa::make_real!(env = "DEFAULT_TRAVEL_SPEED_PS", 300.0)
                    };

                    /// Default units per workspace unit
                    const DEFAULT_UNITS_PER_WU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_UNITS_PER_WU", all = 1.0)
                    };

                    /// Default micro-steps per axis
                    ///
                    /// Reference: MG90S Analog Servo: Dead-band width: 5 µs:
                    ///
                    /// With PCA9685, which has 12 bits counter, it's 0.005000 period secs per count. Much higher than dead-band width.
                    /// pwm count by angle is 1.1375, which is higher than unit, so we are just the finest we can
                    const DEFAULT_MICRO_STEPS_PER_AXIS: hwa::math::TVector<u16> = const {
                        hwa::make_vector!(env = "DEFAULT_MICRO_STEPS_PER_AXIS", all = 10)
                    };

                    #[const_env::env_item("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY")]
                    const MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY: u32 = 50;

                    /// At most one step per tick and axis: the clock must allow the max speed
                    /// (600 º/s · 10 steps/º). With 100 Hz every servo was limited to 10 º/s
                    #[const_env::env_item("STEP_PLANNER_CLOCK_FREQUENCY")]
                    const STEP_PLANNER_CLOCK_FREQUENCY: u32 = 6_000;

                    #[const_env::env_item("SEGMENT_QUEUE_SIZE")]
                    const SEGMENT_QUEUE_SIZE: u8 = 20;

                    /// Freenove Quadruped Robot Kit (FNK0027/FNK0030): the femur and tibia servos of
                    /// the front-right (A B C) and back-left (I J K) legs are mounted mirrored
                    /// (jointDir = false in FNQR/src/FNQRBasic.cpp). The calibration of each servo
                    /// goes in SERVO_OFFSET (degrees, default 0)
                    const SERVO_DIRECTION: hwa::math::TVector<hwa::math::Real> = hwa::make_vector_real!(
                        env = "SERVO_DIRECTION",
                        x=1.0, y=1.0, z=1.0, a=1.0, b=-1.0, c=-1.0,
                        i=1.0, j=-1.0, k=-1.0, u=1.0, v=1.0, w=1.0
                    );

                    #[const_env::env_item("U_SEGMENT_QUEUE_SIZE")]
                    const U_SEGMENT_QUEUE_SIZE: u8 = 10;

                }
                else if #[cfg(feature = "with-motion-delta-kinematics")] {
                    compile_error!("Work in progress");
                }
                else { // Implicitly Assume with-motion-cartessian-kinematic

                    const DEFAULT_WORLD_SIZE_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_WORLD_SIZE_FU", x=220.0, y=220.0, z=220.0)
                    };

                    const DEFAULT_WORLD_CENTER_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_WORLD_CENTER_FU", x=110.0, y=110.0, z=110.0)
                    };

                    /// Z and E: 250, the most the step planner clock allows them (100 kHz, one step per
                    /// tick, at 400 steps/mm). Above it they were executed slower than planned
                    const DEFAULT_MAX_SPEED_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_SPEED_PS", x=500.0, y=500.0, z=100.0, e=300.0)
                    };

                    const DEFAULT_MAX_ACCEL_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_ACCEL_PS", x=3600.0, y=3600.0, z=3600.0, e=3600.0)
                    };

                    const DEFAULT_MAX_JERK_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_JERK_PS", x=7200.0, y=7200.0, z=7200.0, e=7200.0)
                    };
                    /// Default max speed in physical units by second
                    const DEFAULT_TRAVEL_SPEED_PS: hwa::math::Real = const {
                        hwa::make_real!(env = "DEFAULT_TRAVEL_SPEED_PS", 300.0)
                    };

                    const DEFAULT_UNITS_PER_WU: hwa::math::TVector<hwa::math::Real> = const {
                       hwa::make_vector_real!(env = "DEFAULT_UNITS_PER_WU", x=10.0, y=10.0, z=50.0, e=50.0)
                    };

                    /// Default micro-steps per axis
                    const DEFAULT_MICRO_STEPS_PER_AXIS: hwa::math::TVector<u16> = const {
                        hwa::make_vector!(env = "DEFAULT_MICRO_STEPS_PER_AXIS", all = 8)
                    };

                    #[const_env::env_item("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY")]
                    const MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY: u32 = 400;

                    #[const_env::env_item("STEP_PLANNER_CLOCK_FREQUENCY")]
                    const STEP_PLANNER_CLOCK_FREQUENCY: u32 = 100_000;

                    #[const_env::env_item("SEGMENT_QUEUE_SIZE")]
                    const SEGMENT_QUEUE_SIZE: u8 = 20;

                }
            }
        }
    }

    //#endregion

    //#region Constant settings for with-hot-end feature [...]

    cfg_if::cfg_if! {
        if #[cfg(feature="with-hot-end")] {

            #[const_env::env_item("HOT_END_ADC_V_REF_DEFAULT_MV")]
            const HOT_END_ADC_V_REF_DEFAULT_MV: u16 = 3300;

            #[const_env::env_item("HOT_END_ADC_V_REF_DEFAULT_SAMPLE")]
            const HOT_END_ADC_V_REF_DEFAULT_SAMPLE: u16 = 4095;

            #[const_env::env_item("HOT_END_THERM_BETA")]
            const HOT_END_THERM_BETA: f32 = 3950.0;

            #[const_env::env_item("HOT_END_THERM_NOMINAL_RESISTANCE")]
            const HOT_END_THERM_NOMINAL_RESISTANCE: f32 = 100_000.0;

            /// 4685 Ω: what the builds of the repository took from its `.cargo/config.toml` until it
            /// left the value to each board (a slight correction of the nominal 4.7 kΩ, 2024)
            #[const_env::env_item("HOT_END_THERM_PULL_UP_RESISTANCE")]
            const HOT_END_THERM_PULL_UP_RESISTANCE: f32 = 4685.0;
        }
    }

    //#endregion

    //#region Constant settings for with-hot-bed feature [...]

    cfg_if::cfg_if! {
        if #[cfg(feature="with-hot-bed")] {

            #[const_env::env_item("HOT_BED_ADC_V_REF_DEFAULT_MV")]
            const HOT_BED_ADC_V_REF_DEFAULT_MV: u16 = 3300;

            #[const_env::env_item("HOT_BED_ADC_V_REF_DEFAULT_SAMPLE")]
            const HOT_BED_ADC_V_REF_DEFAULT_SAMPLE: u16 = 4095;

            #[const_env::env_item("HOT_BED_THERM_BETA")]
            const HOT_BED_THERM_BETA: f32 = 3950.0;

            #[const_env::env_item("HOT_BED_THERM_NOMINAL_RESISTANCE")]
            const HOT_BED_THERM_NOMINAL_RESISTANCE: f32 = 100_000.0;

            /// 4685 Ω: what the builds of the repository took from its `.cargo/config.toml` until it
            /// left the value to each board (a slight correction of the nominal 4.7 kΩ, 2024)
            #[const_env::env_item("HOT_BED_THERM_PULL_UP_RESISTANCE")]
            const HOT_BED_THERM_PULL_UP_RESISTANCE: f32 = 4685.0;
        }
    }

    //#endregion

    //#region Constant settings for with-chamber feature [...]

    cfg_if::cfg_if! {
        if #[cfg(feature="with-chamber")] {

            #[const_env::env_item("CHAMBER_ADC_V_REF_DEFAULT_MV")]
            const CHAMBER_ADC_V_REF_DEFAULT_MV: u16 = 3300;

            #[const_env::env_item("CHAMBER_ADC_V_REF_DEFAULT_SAMPLE")]
            const CHAMBER_ADC_V_REF_DEFAULT_SAMPLE: u16 = 4095;

            #[const_env::env_item("CHAMBER_THERM_BETA")]
            const CHAMBER_THERM_BETA: f32 = 3950.0;

            #[const_env::env_item("CHAMBER_THERM_NOMINAL_RESISTANCE")]
            const CHAMBER_THERM_NOMINAL_RESISTANCE: f32 = 100_000.0;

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

    cfg_if::cfg_if! {
        if #[cfg(all(feature = "with-motion", feature = "with-motion-broadcast"))] {
            type MotionBroadcastChannelMutexType = types::MotionBroadcastChannelMutexType;

            type MotionSenderMutexStrategy = types::MotionSenderMutexStrategy;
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
        if #[cfg(feature = "with-spi")] {
            #[const_env::env_item("SPI_FREQUENCY")]
            const SPI_FREQUENCY: u32 = 20_000_000;
            type SpiController = types::Spi1MutexStrategyType;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-i2c")] {
            #[const_env::env_item("I2C_FREQUENCY")]
            const I2C_FREQUENCY: u32 = 1_000_000;
            type I2cMotionMutexStrategy = types::I2cMotionMutexStrategy;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            type StepActuatorMutexStrategy = types::StepActuatorMutexStrategy;
            type StepActuator = device::StepActuator;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-ps-on")] {
            type PSOnMutexStrategy = types::PSOnMutexStrategy;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-probe")] {
            type ProbePwm = types::ProbeMutexStrategy;
            type ProbePwmChannel = hwa::HwiResource<device::ProbePwmChannel>;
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
        if #[cfg(all(feature = "with-hot-end", multi_extruder))] {
            type ExtraHotEndAdc = types::HotEndAdcMutexStrategy;
            type ExtraHotEndAdcPin = hwa::HwiResource<device::HotEndAdcPin>;
            type ExtraHotEndPwm = types::HotEndPwmMutexStrategy;
            type ExtraHotEndPwmChannel = hwa::HwiResource<device::HotEndPwmChannel>;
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
        if #[cfg(feature = "with-fan-layer")] {
            type FanLayerPwm = types::FanLayerPwmMutexStrategy;
            type FanLayerPwmChannel = hwa::HwiResource<device::FanLayerPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-laser-or-spindle")] {
            type LaserPwm = types::LaserPwmMutexStrategy;
            type LaserPwmChannel = hwa::HwiResource<device::LaserPwmChannel>;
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
        if #[cfg(feature = "with-sd-card")] {
            #[const_env::env_item("SD_CARD_MAX_FILES")]
            const SD_CARD_MAX_FILES: usize = 8;
            #[const_env::env_item("SD_CARD_MAX_DIRS")]
            const SD_CARD_MAX_DIRS: usize = 8;
            type SDCardBlockDevice = types::SDCardBlockDevice;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-eeprom")] {
            type EepromMutexStrategy = types::EepromMutexStrategy;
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
            const TRINAMIC_UART_BAUD_RATE: u32 = 128;
            type TrinamicUartDevice = device::TrinamicUart;
        }
    }

    //#endregion

    /// Initialize the logger (optional)
    fn init_logger() {
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-log")] {
                use std::io::Write;
                let env = env_logger::Env::new().default_filter_or("info");
                let _ = env_logger::builder()
                    .parse_env(env)
                    .format(|buf, record| {
                        writeln!(buf, "{}: {}", record.level(), record.args())
                    })
                    .try_init();
            }
        }
    }

    /// Initialize the heap allocator (if needed)
    fn init_heap() {}

    // The HWI initialization
    async fn init(_spawner: embassy_executor::Spawner) -> HwiContext<Self> {

        let _pin_state = hwa::make_static_ref!(
            "GlobalPinState",
            mocked_peripherals::PinsCell<mocked_peripherals::PinState>,
            mocked_peripherals::PinsCell::new(mocked_peripherals::PinState::new())
        );

        cfg_if::cfg_if! {
            if #[cfg(all(feature = "with-serial-usb"))] {
                let (usb_tx_device, usb_rx_device) = device::SerialUsbDevice::new(usb_socket_path().to_string()).await.split();
                let serial_usb_tx = hwa::make_static_async_controller!(
                    "UsbTx",
                    types::SerialUsbTxMutexStrategy,
                    usb_tx_device
                );
                let serial_usb_rx_stream = mocked_peripherals::MockedUartNamedPipeRxInputStream::new(usb_rx_device);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(all(feature = "with-serial-port-1"))] {
                let (serial_port_1_tx_device, serial_port_1_rx_device) = device::SerialPort1Device::new(_spawner.make_send()).split();
                let serial_port_1_tx = hwa::make_static_async_controller!(
                    "UartPort1Tx",
                    types::SerialPort1TxMutexStrategy,
                    serial_port_1_tx_device
                );
                let serial_port_1_rx_stream = device::SerialPort1Rx::new(serial_port_1_rx_device);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(all(feature = "with-serial-port-2"))] {
                let (uart_port_2_tx_device, uart_port_2_rx_device) = device::SerialPort2Device::new().split();
                let serial_port_2_tx = hwa::make_static_async_controller!(
                    "UartPort2Tx",
                    types::SerialPort2TxMutexStrategy,
                    uart_port_2_tx_device
                );
                let serial_port_2_rx_stream = device::SerialPort2Rx::new(uart_port_2_rx_device);
            }
        }

        #[cfg(feature = "with-trinamic")]
        let trinamic_uart = device::TrinamicUart::new();

                cfg_if::cfg_if! {
            if #[cfg(feature = "with-spi")] {
                let spi = hwa::make_static_async_controller!(
                    "SPI1",
                    types::Spi1MutexStrategyType,
                    device::Spi::new()

                );
                hwa::info!("SPI done");
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-i2c")] {
                let i2c = hwa::make_static_async_controller!(
                    "I2C1",
                    types::I2cMotionMutexStrategy,
                    device::I2c::new().await

                );
                hwa::info!("I2C done");
            }
        }


        cfg_if::cfg_if! {
            if #[cfg(feature = "with-motion")] {
                let motion_pins = device::StepActuator {
                    x_enable_pin: mocked_peripherals::MockedIOPin::new(4, _pin_state),
                    y_enable_pin: mocked_peripherals::MockedIOPin::new(5, _pin_state),
                    z_enable_pin: mocked_peripherals::MockedIOPin::new(6, _pin_state),
                    e_enable_pin: mocked_peripherals::MockedIOPin::new(7, _pin_state),
                    #[cfg(feature = "with-endstops")]
                    x_endstop_pin: mocked_peripherals::MockedIOPin::new(8, _pin_state),
                    #[cfg(feature = "with-endstops")]
                    y_endstop_pin: mocked_peripherals::MockedIOPin::new(9, _pin_state),
                    #[cfg(feature = "with-endstops")]
                    z_endstop_pin: mocked_peripherals::MockedIOPin::new(10, _pin_state),
                    #[cfg(feature = "with-endstops")]
                    e_endstop_pin: mocked_peripherals::MockedIOPin::new(11, _pin_state),
                    x_step_pin: mocked_peripherals::MockedIOPin::new(12, _pin_state),
                    y_step_pin: mocked_peripherals::MockedIOPin::new(13, _pin_state),
                    z_step_pin: mocked_peripherals::MockedIOPin::new(14, _pin_state),
                    e_step_pin: mocked_peripherals::MockedIOPin::new(15, _pin_state),
                    x_dir_pin: mocked_peripherals::MockedIOPin::new(16, _pin_state),
                    y_dir_pin: mocked_peripherals::MockedIOPin::new(17, _pin_state),
                    z_dir_pin: mocked_peripherals::MockedIOPin::new(18, _pin_state),
                    e_dir_pin: mocked_peripherals::MockedIOPin::new(19, _pin_state),
                    // The extra extruders: pins 40 (step), 50 (dir), 60 (enable) and on
                    #[cfg(all(feature = "with-e-axis", multi_extruder))]
                    extra_e_step_pins: core::array::from_fn(|i| mocked_peripherals::MockedIOPin::new(40 + i as u8, _pin_state)),
                    #[cfg(all(feature = "with-e-axis", multi_extruder))]
                    extra_e_dir_pins: core::array::from_fn(|i| mocked_peripherals::MockedIOPin::new(50 + i as u8, _pin_state)),
                    #[cfg(all(feature = "with-e-axis", multi_extruder))]
                    extra_e_enable_pins: core::array::from_fn(|i| mocked_peripherals::MockedIOPin::new(60 + i as u8, _pin_state)),
                    #[cfg(all(feature = "with-e-axis", multi_extruder))]
                    active_extruder: 0,
                };

                cfg_if::cfg_if! {
                    if #[cfg(feature = "with-motion-broadcast")] {
                        let motion_sender = i2c.clone();
                    }
                }
                hwa::debug!("motion_driver done");
            }
        }

        #[cfg(any(
            feature = "with-probe",
            feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber",
            feature = "with-fan-layer",
            feature = "with-fan-extra-1",
            feature = "with-laser-or-spindle",
            feature = "with-coolant"
        ))]
        let pwm1 = hwa::make_static_sync_controller!(
            "Pwm1Controller",
            types::Pwm1MutexStrategy,
            device::Pwm1::new(20, _pin_state)
        );

        #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
        let adc_any = hwa::make_static_async_controller!(
            "Adc1Controller",
            types::Adc1MutexStrategy,
            device::Adc1::new(0, 3300)
        );

        #[cfg(feature = "with-motion")]
        hwa::debug!("motion_planner done");

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-probe")] {
                let probe_pwm = pwm1.clone();
                // Every output has a channel of its own in the shared PWM: on channel 0 they would
                // overwrite each other's duty (e.g. the hot-end PID the extra fan power)
                let probe_pwm_channel = hwa::HwiResource::new(0u8);
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-hot-end")] {
                let hot_end_adc = adc_any.clone();
                let hot_end_adc_pin = hwa::HwiResource::new(mocked_peripherals::MockedIOPin::new(crate::simulation::HEATER_ADC_PIN[crate::simulation::Heater::HotEnd as usize], _pin_state));
                let hot_end_pwm= pwm1.clone();
                let hot_end_pwm_channel = hwa::HwiResource::new(crate::simulation::HEATER_PWM_CHANNEL[crate::simulation::Heater::HotEnd as usize]);
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-hot-bed")] {
                let hot_bed_adc = adc_any.clone();
                let hot_bed_adc_pin = hwa::HwiResource::new(mocked_peripherals::MockedIOPin::new(crate::simulation::HEATER_ADC_PIN[crate::simulation::Heater::HotBed as usize], _pin_state));
                let hot_bed_pwm= pwm1.clone();
                let hot_bed_pwm_channel = hwa::HwiResource::new(crate::simulation::HEATER_PWM_CHANNEL[crate::simulation::Heater::HotBed as usize]);
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(all(feature = "with-hot-end", multi_extruder))] {
                use crate::simulation::{Heater, HEATER_ADC_PIN, HEATER_PWM_CHANNEL};
                let extra_hot_end_adc = adc_any.clone();
                let extra_hot_end_pwm = pwm1.clone();
                let extra_hot_end_pins = core::array::from_fn(|i| {
                    let heater = Heater::hot_end(i + 1) as usize;
                    (
                        hwa::HwiResource::new(mocked_peripherals::MockedIOPin::new(HEATER_ADC_PIN[heater], _pin_state)),
                        hwa::HwiResource::new(HEATER_PWM_CHANNEL[heater]),
                    )
                });
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-chamber")] {
                let chamber_adc = adc_any.clone();
                let chamber_adc_pin = hwa::HwiResource::new(mocked_peripherals::MockedIOPin::new(crate::simulation::HEATER_ADC_PIN[crate::simulation::Heater::Chamber as usize], _pin_state));
                let chamber_pwm = pwm1.clone();
                let chamber_pwm_channel = hwa::HwiResource::new(crate::simulation::HEATER_PWM_CHANNEL[crate::simulation::Heater::Chamber as usize]);
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-fan-layer")] {
                let fan_layer_pwm = pwm1.clone();
                let fan_layer_pwm_channel = hwa::HwiResource::new(3u8);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-sd-card")] {
                let sd_card_block_device = {
                    // The image in `PRINTHOR_SDCARD_IMG`, or the one of the repository checkout
                    let path = std::env::var("PRINTHOR_SDCARD_IMG").unwrap_or_else(|_| {
                        concat!(env!("CARGO_MANIFEST_DIR"), "/../../data/sdcard.img").to_string()
                    });
                    hwa::info!("Loading sdcard.img from {}", path.as_str());
                    device::SDCardBlockDevice::new(path)
                };
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-laser-or-spindle")] {
                let laser_pwm = pwm1.clone();
                let laser_pwm_channel = hwa::HwiResource::new(4u8);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-fan-extra-1")] {
                let fan_extra1_pwm = pwm1.clone();
                let fan_extra1_pwm_channel = hwa::HwiResource::new(5u8);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-coolant")] {
                let coolant_pwm = pwm1.clone();
                let coolant_pwm_channel = hwa::HwiResource::new(6u8);
            }
        }

        hwa::HwiContext {
            sys_watch_dog: hwa::make_static_async_controller!(
                "WatchDogController",
                types::WatchDogMutexStrategy,
                device::WatchDog::new(_spawner.make_send(), Self::WATCHDOG_TIMEOUT_US)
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
            i2c,
            #[cfg(feature = "with-ps-on")]
            ps_on: hwa::make_static_sync_controller!(
                "PSOnController",
                types::PSOnMutexStrategy,
                device::PsOnPin::new(21, _pin_state)
            ),
            #[cfg(feature = "with-motion")]
            motion_pins,
            #[cfg(all(feature = "with-motion", feature = "with-motion-broadcast"))]
            motion_sender,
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
            #[cfg(all(feature = "with-hot-end", multi_extruder))]
            extra_hot_end_adc,
            #[cfg(all(feature = "with-hot-end", multi_extruder))]
            extra_hot_end_pwm,
            #[cfg(all(feature = "with-hot-end", multi_extruder))]
            extra_hot_end_pins,
            #[cfg(feature = "with-chamber")]
            chamber_adc,
            #[cfg(feature = "with-chamber")]
            chamber_adc_pin,
            #[cfg(feature = "with-chamber")]
            chamber_pwm,
            #[cfg(feature = "with-chamber")]
            chamber_pwm_channel,
            #[cfg(feature = "with-fan-layer")]
            fan_layer_pwm,
            #[cfg(feature = "with-fan-layer")]
            fan_layer_pwm_channel,
            #[cfg(feature = "with-sd-card")]
            sd_card_block_device,
            #[cfg(feature = "with-eeprom")]
            eeprom: hwa::make_static_async_controller!(
                "Eeprom",
                types::EepromMutexStrategy,
                device::Eeprom::new()
            ),
            #[cfg(feature = "with-motion-broadcast")]
            high_priority_core: hwa::NoDevice,
            #[cfg(feature = "with-motion-core")]
            motion_core: (),
        }
    }

    /// Resets the MCU/CPU
    fn sys_reset() {
        hwa::info!("Finishing process. Native board has not the capacity to restart");
        std::process::exit(0);
    }

    /// Stop the MCU/CPU
    fn sys_stop() {
        hwa::info!("Sending terminate signal");
        TERMINATION.signal(true);
    }


    fn interrupt_free<F, R>(f: F) -> R
    where
        F: FnOnce() -> R
    {
        f()
    }


    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            fn setup_ticker() {
                hwa::info!("[task_stepper_ticker] starting");

                let _ = thread_priority::ThreadBuilder::default().name("Ticker")
                    .spawn(move |_result| {
                        // Woken by resume_ticker while paused
                        let _ = TICKER_THREAD.set(std::thread::current());
                        let max_freq = Contract::STEP_PLANNER_CLOCK_FREQUENCY as f32;
                        let pulse_period = std::time::Duration::from_secs_f32(1.0/max_freq);
                        let mut next_frame = std::time::Instant::now();
                        // This is printed out from within the spawned thread.
                        loop {
                            if TERMINATION.signaled() {
                                break;
                            }
                            if TICKER_SIGNAL.signaled() {
                                unsafe {
                                    do_tick();
                                }
                                if let Some(delay) = next_frame.checked_duration_since(
                                    std::time::Instant::now()
                                ) {
                                    std::thread::sleep(delay);
                                }
                                next_frame += pulse_period;
                            }
                            else {
                                // Until resumed (a plan queued after the executor stopped it, see
                                // TICKER_STOPS_WHEN_IDLE), or the termination is checked again
                                std::thread::park_timeout(std::time::Duration::from_millis(500));
                                next_frame = std::time::Instant::now();
                            }
                        }
                    }).map_err(|_e| hwa::raise_init_failure("step ticker (its thread)"));
            }

            /// Also from the step ticker itself (see [Self::TICKER_STOPS_WHEN_IDLE]): no logging
            fn pause_ticker() {
                TICKER_SIGNAL.reset();
            }

            /// Also from a critical section (see [Self::TICKER_STOPS_WHEN_IDLE]): no logging
            fn resume_ticker() {
                TICKER_SIGNAL.signal(true);
                if let Some(ticker) = TICKER_THREAD.get() {
                    ticker.unpark();
                }
            }

            /// As the boards that do it: the stop and the start are exercised by the tests
            const TICKER_STOPS_WHEN_IDLE: bool = true;
        }
    }

    /// No core to hand over: a thread plays it
    #[cfg(feature = "with-motion-core")]
    type MotionCore = ();

    /// The motion core of the dual core boards (RP2040's core 1): a thread with its own executor,
    /// so that the motion tasks run concurrently with the rest, as on the board. The step ticker
    /// (its own thread) reaches the executor through critical sections, from either
    #[cfg(feature = "with-motion-core")]
    fn launch_motion_core<F>(_core: Self::MotionCore, init: F)
    where
        F: FnOnce(embassy_executor::Spawner) + Send + 'static,
    {
        let launched = std::thread::Builder::new().name("MotionCore".into()).spawn(move || {
            let executor: &'static mut embassy_executor::Executor =
                std::boxed::Box::leak(std::boxed::Box::new(embassy_executor::Executor::new()));
            executor.run(init)
        });
        match launched {
            Ok(_) => hwa::info!("Motion core (a thread) started"),
            Err(_e) => hwa::raise_init_failure("motion core (its thread)"),
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion-broadcast")] {

            type HighPriorityCore = hwa::NoDevice;

            fn launch_high_priotity<S: 'static + Sized + Send>(_core: Self::HighPriorityCore, token: embassy_executor::SpawnToken<S>) -> Result<(),()>
            {
                use std::sync::{Arc, Mutex};

                let tk = Arc::new(Mutex::new(Some(SendWrapper::new(token))));

                thread_priority::ThreadBuilder::default()
                    .name("Broadcaster")
                    .priority(thread_priority::ThreadPriority::Max)
                    .spawn(move |_result| {
                        // This is printed out from within the spawned thread.
                        let executor = hwa::make_static_ref!(
                            "Executor",
                            embassy_executor::Executor,
                            embassy_executor::Executor::new()
                        );
                        executor.run(move |_spawner: embassy_executor::Spawner| {
                            use std::ops::DerefMut;
                            let spawner = _spawner.make_send();
                            let mut mg = tk.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
                            match mg.deref_mut().take() {
                                Some(t) => spawner.spawn(t.inner),
                                None => hwa::raise_init_failure("motion broadcast task (no task to spawn)"),
                            }
                        });
                    })
                    .map(|_| ())
                    // Reported by the caller as an unrecoverable failure of the start-up
                    .map_err(|_e| ())
            }
        }
    }
}

//#region "Custom machinery"

pub(crate) static TERMINATION: hwa::PersistentState<hwa::AsyncCsMutexType, bool> = hwa::PersistentState::new();

cfg_if::cfg_if! {
    if #[cfg(feature = "with-motion")] {
        pub(crate) static TICKER_SIGNAL: hwa::PersistentState<hwa::AsyncCsMutexType, bool> = hwa::PersistentState::new();
        /// The thread of the step ticker (see `setup_ticker`)
        pub(crate) static TICKER_THREAD: std::sync::OnceLock<std::thread::Thread> = std::sync::OnceLock::new();

        unsafe extern "Rust" {fn do_tick();}
    }
}

//#endregion

cfg_if::cfg_if!{
    if #[cfg(feature = "with-motion-broadcast")] {
        struct SendWrapper<T> {
            pub inner: T
        }
        impl<T> SendWrapper<T> {
            const fn new (inner: T) -> Self {
                Self { inner }
            }
        }
        unsafe impl<T> Send for SendWrapper<T> {}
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

        const ANTHROPOMORFIC_WORLD_SIZE_WU: hwa::math::TVector<hwa::math::Real> = hwa::make_vector_real!(
            env = "DEFAULT_WORLD_SIZE_FU",
            x=250.0, y=250.0, z=140.0,
            a=250.0, b=250.0, c=140.0,
            i=250.0, j=250.0, k=140.0,
            u=250.0, v=250.0, w=140.0,
        );

        const ANTHROPOMORFIC_TRANSFORMER: hwa::kinematics::anthropomorphic_3dof::Quadruped =
            hwa::kinematics::anthropomorphic_3dof::Quadruped::new(
                #[cfg(all(feature = "with-x-axis", feature = "with-y-axis", feature = "with-z-axis"))]
                hwa::kinematics::anthropomorphic_3dof::SingleActuator::new(
                    hwa::make_real!(70.0),
                    hwa::make_real!(24.0),
                    hwa::make_real!(55.0),
                    hwa::make_real!(70.0),
                    hwa::make_real!(45.0),
                    hwa::make_real!(0.0),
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
                    hwa::make_real!(45.0),
                    hwa::make_real!(0.0),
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
                    hwa::make_real!(45.0),
                    hwa::make_real!(0.0),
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
                    hwa::make_real!(45.0),
                    hwa::make_real!(0.0),
                    hwa::make_real!(90.0),
                    hwa::CoordSel::U, hwa::CoordSel::V, hwa::CoordSel::W,
                    hwa::CoordSel::U, hwa::CoordSel::V, hwa::CoordSel::W,
                ),
            );
    }
}
