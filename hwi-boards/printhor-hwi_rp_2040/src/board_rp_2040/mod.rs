//! HWI module for RPI Pico (RP 2040)
//!
//! https://github.com/raspberrypi/pico-sdk/blob/1.5.0/src/rp2040/hardware_regs/rp2040.svd

use printhor_hwa_common as hwa;
use hwa::HwiContract;
use printhor_hwa_common::SerialTxWrapper;

mod device;
mod types;

// Draft board: what is not mapped yet (the SKR Pico has them)
#[cfg(feature = "with-eeprom")]
compile_error!("Raspberry Pi Pico: the EEPROM (settings in the flash, M500) is not implemented on this board yet (see the SKR Pico)");
#[cfg(any(feature = "with-hot-end", feature = "with-hot-bed"))]
compile_error!("Raspberry Pi Pico: the heaters (hot-end, hot-bed) are not mapped on this board yet (see the SKR Pico)");
#[cfg(any(feature = "with-fan-layer", feature = "with-fan-extra-1"))]
compile_error!("Raspberry Pi Pico: the fans are not mapped on this board yet (see the SKR Pico)");
#[cfg(feature = "with-probe")]
compile_error!("Raspberry Pi Pico: the probe is not mapped on this board yet (see the SKR Pico)");

#[cfg(feature = "with-motion-core")]
compile_error!("with-motion-core is not implemented on the Raspberry Pi Pico board (its core 1 runs the motion broadcast)");

pub(crate) mod io;

#[cfg(feature = "with-coolant")]
compile_error!("with-coolant is not mapped on the Raspberry Pi Pico board (see the SKR Pico)");

#[global_allocator]
static HEAP: embedded_alloc::LlffHeap = embedded_alloc::LlffHeap::empty();

/// The channel of the M117 messages (the display): `serial-usb`, `serial-port-1`, `serial-port-2` or
/// `internal` (no port). Overridable at build time with the `DISPLAY_CHANNEL` environment variable
#[const_env::env_item("DISPLAY_CHANNEL")]
const DISPLAY_CHANNEL: &str = "internal";

/// The channel of the M118 messages (the host): `serial-usb`, `serial-port-1`, `serial-port-2` or
/// `internal` (no port). Overridable at build time with the `HOST_CHANNEL` environment variable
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
    const MACHINE_TYPE: &'static str = "RP2040";
    const MACHINE_BOARD: &'static str = "TBD";
    /// ARM Cortex M0+ @133MHZ, 264kB SRAM, 2048kB Program
    const MACHINE_PROCESSOR: &'static str = "RP2040";

    /// 133 MHz: the highest system clock at the nominal core voltage. The PLL is set to it at
    /// start-up (embassy-rp would run at 125 MHz otherwise)
    const PROCESSOR_SYS_CK_MHZ: u32 = 133_000_000;

    //#endregion

    //#region "Watchdog settings"

    #[const_env::env_item("WATCHDOG_TIMEOUT_US")]
    const WATCHDOG_TIMEOUT_US: u32 = 5_000_000;

    //#endregion

    //#region "Memory management/tracking settings"

    #[const_env::env_item("MAX_HEAP_SIZE_BYTES")]
    const MAX_HEAP_SIZE_BYTES: usize = 512;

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
                    compile_error!("Not implemented");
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

    //#region Constant settings for with-hot-end feature [...]

    cfg_if::cfg_if! {
        if #[cfg(feature="with-hot-end")] {

            #[const_env::env_item("HOT_END_ADC_V_REF_DEFAULT_MV")]
            const HOT_END_ADC_V_REF_DEFAULT_MV: u16 = todo!("fill me");

            #[const_env::env_item("HOT_END_ADC_V_REF_DEFAULT_SAMPLE")]
            const HOT_END_ADC_V_REF_DEFAULT_SAMPLE: u16 = todo!("fill me");

            #[const_env::env_item("HOT_END_THERM_BETA")]
            const HOT_END_THERM_BETA: f32 = todo!("fill me");

            #[const_env::env_item("HOT_END_THERM_NOMINAL_RESISTANCE")]
            const HOT_END_THERM_NOMINAL_RESISTANCE: f32 = todo!("fill me");

            #[const_env::env_item("HOT_END_THERM_PULL_UP_RESISTANCE")]
            const HOT_END_THERM_PULL_UP_RESISTANCE: f32 = todo!("fill me");
        }
    }
    cfg_if::cfg_if! {
        if #[cfg(feature="with-hot-bed")] {

            #[const_env::env_item("HOT_BED_ADC_V_REF_DEFAULT_MV")]
            const HOT_BED_ADC_V_REF_DEFAULT_MV: u16 = todo!("fill me");

            #[const_env::env_item("HOT_BED_ADC_V_REF_DEFAULT_SAMPLE")]
            const HOT_BED_ADC_V_REF_DEFAULT_SAMPLE: u16 = todo!("fill me");

            #[const_env::env_item("HOT_BED_THERM_BETA")]
            const HOT_BED_THERM_BETA: f32 = todo!("fill me");

            #[const_env::env_item("HOT_BED_THERM_NOMINAL_RESISTANCE")]
            const HOT_BED_THERM_NOMINAL_RESISTANCE: f32 = todo!("fill me");

            #[const_env::env_item("HOT_BED_THERM_PULL_UP_RESISTANCE")]
            const HOT_BED_THERM_PULL_UP_RESISTANCE: f32 = todo!("fill me");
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
            type SpiController = types::Spi1MutexStrategyType;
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

        //#endregion

        //#region "RCC setup"

        // UNAVOIDABLE-PANIC: the system clock is a build constant (PROCESSOR_SYS_CK_MHZ): a frequency
        // the PLL cannot make fails at every boot, before anything else runs. Another clock would change
        // every timing of the firmware without notice
        let p = embassy_rp::init(embassy_rp::config::Config::new(
            embassy_rp::clocks::ClockConfig::system_freq(Self::PROCESSOR_SYS_CK_MHZ)
                .expect("A valid system clock"),
        ));
        hwa::info!("System clock: {} Hz", embassy_rp::clocks::clk_sys_freq());

        // embassy-rp >= 0.9 requires binding the DMA channel interrupts too. All RP2040 DMA
        // channels share DMA_IRQ_0, which can only be bound once, so every binding lives here.
        embassy_rp::bind_interrupts!(struct BoardIrqs {
            #[cfg(feature = "with-serial-port-1")]
            UART0_IRQ => embassy_rp::uart::InterruptHandler<embassy_rp::peripherals::UART0>;
            #[cfg(feature = "with-serial-port-2")]
            UART1_IRQ => embassy_rp::uart::InterruptHandler<embassy_rp::peripherals::UART1>;
            #[cfg(any(feature = "with-serial-port-1", feature = "with-serial-port-2"))]
            DMA_IRQ_0 =>
                #[cfg(feature = "with-serial-port-1")]
                embassy_rp::dma::InterruptHandler<embassy_rp::peripherals::DMA_CH0>,
                #[cfg(feature = "with-serial-port-1")]
                embassy_rp::dma::InterruptHandler<embassy_rp::peripherals::DMA_CH1>,
                #[cfg(feature = "with-serial-port-2")]
                embassy_rp::dma::InterruptHandler<embassy_rp::peripherals::DMA_CH2>,
                #[cfg(feature = "with-serial-port-2")]
                embassy_rp::dma::InterruptHandler<embassy_rp::peripherals::DMA_CH3>;
            #[cfg(feature = "with-i2c")]
            I2C0_IRQ => embassy_rp::i2c::InterruptHandler<embassy_rp::peripherals::I2C0>;
        });

        let watchdog = device::Watchdog::new(p.WATCHDOG);

        //#endregion

        //#region "with-serial-usb"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-serial-usb")] {

                embassy_rp::bind_interrupts!(struct UsbIrqs {
                    USBCTRL_IRQ => embassy_rp::usb::InterruptHandler<embassy_rp::peripherals::USB>;
                });

                hwa::info!("Creating USB Driver");

                let mut usb_serial_device = io::serial_usb::SerialUsbDevice::new(
                    device::SerialUsbDriver::new(p.USB, UsbIrqs)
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

                let mut cfg = embassy_rp::uart::Config::default();
                cfg.baudrate = Self::SERIAL_PORT1_BAUD_RATE;
                cfg.data_bits = embassy_rp::uart::DataBits::DataBits8;
                cfg.stop_bits = embassy_rp::uart::StopBits::STOP1;
                cfg.parity = embassy_rp::uart::Parity::ParityNone;

                let dev = embassy_rp::uart::Uart::new(p.UART0,
                    p.PIN_0, p.PIN_1,
                    BoardIrqs,
                    p.DMA_CH0,
                    p.DMA_CH1,
                    cfg,
                );
                let (serial_port_1_tx_device, serial_port1_rx_device) =
                    dev.split();

                let serial_port_1_tx = hwa::make_static_async_controller!(
                    "SerialPort1Tx",
                    types::SerialPort1TxMutexStrategy,
                    SerialTxWrapper::new(io::serial_port_1::SerialPort1TxAdapter::new(serial_port_1_tx_device), Self::SERIAL_PORT1_BAUD_RATE),
                );
                let serial_port_1_rx_stream = io::serial_port_1::SerialPort1RxInputStream::new(serial_port1_rx_device);
            }
        }

        //#endregion

        //#region "with-serial-port-2"

        cfg_if::cfg_if! {
            if #[cfg(all(feature = "with-serial-port-2"))] {

                let mut cfg = embassy_rp::uart::Config::default();
                cfg.baudrate = Self::SERIAL_PORT2_BAUD_RATE;
                cfg.data_bits = embassy_rp::uart::DataBits::DataBits8;
                cfg.stop_bits = embassy_rp::uart::StopBits::STOP1;
                cfg.parity = embassy_rp::uart::Parity::ParityNone;

                let dev = embassy_rp::uart::Uart::new(p.UART1,
                    p.PIN_4, p.PIN_5,
                    BoardIrqs,
                    p.DMA_CH2,
                    p.DMA_CH3,
                    cfg,
                );
                let (serial_port_2_tx_device, serial_port2_rx_device) =
                    dev.split();

                let serial_port_2_tx = hwa::make_static_async_controller!(
                    "SerialPort2Tx",
                    types::SerialPort2TxMutexStrategy,
                    SerialTxWrapper::new(io::serial_port_2::SerialPort2TxAdapter::new(serial_port_2_tx_device), Self::SERIAL_PORT2_BAUD_RATE),
                );
                let serial_port_2_rx_stream = io::serial_port_2::SerialPort2RxInputStream::new(serial_port2_rx_device);
            }
        }

        //#endregion

        //#region "with-i2c"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-i2c")] {
                let i2c = {
                    /// The driver of I2C0 (SCL GPIO17, SDA GPIO16). Creating it resets the
                    /// controller
                    fn new_i2c(
                        i2c0: embassy_rp::Peri<'static, embassy_rp::peripherals::I2C0>,
                        scl: embassy_rp::Peri<'static, embassy_rp::peripherals::PIN_17>,
                        sda: embassy_rp::Peri<'static, embassy_rp::peripherals::PIN_16>,
                    ) -> io::motion_i2c::I2cBus {
                        let mut cfg = embassy_rp::i2c::Config::default();
                        cfg.frequency = <Contract as HwiContract>::I2C_FREQUENCY;
                        embassy_rp::i2c::I2c::new_async(i2c0, scl, sda, BoardIrqs, cfg)
                    }

                    /// After a transfer timeout: frees the bus and creates the driver again
                    fn reinit_i2c() -> io::motion_i2c::I2cBus {
                        // Safety: only called by the BoundedI2c that owns I2C0 and its pins, which
                        // replaces its driver (a stateless handle, without Drop) by this one
                        unsafe {
                            io::motion_i2c::recover_bus(
                                embassy_rp::peripherals::PIN_17::steal().into(),
                                embassy_rp::peripherals::PIN_16::steal().into(),
                                <Contract as HwiContract>::I2C_FREQUENCY,
                            );
                            new_i2c(
                                embassy_rp::peripherals::I2C0::steal(),
                                embassy_rp::peripherals::PIN_17::steal(),
                                embassy_rp::peripherals::PIN_16::steal(),
                            )
                        }
                    }

                    hwa::make_static_async_controller!(
                        "I2C0",
                        types::I2cMutexStrategyType,
                        io::motion_i2c::MotionI2c::new(io::motion_i2c::BoundedI2c::new(
                            new_i2c(p.I2C0, p.PIN_17, p.PIN_16),
                            Self::I2C_FREQUENCY,
                            reinit_i2c,
                        )).await
                    )
                };
                #[cfg(feature = "with-motion-broadcast")]
                let motion_sender = i2c.clone();
            }
        }

        //#endregion

        //#region "with-spi"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-spi")] {
                let spi1 = compile_error!("Provide me")
            }
        }

        //#endregion

        //#region "with-sd-card"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-sd-card")] {
                let sd_card_block_device = hwa::sd_card_spi::SPIAdapter::new(
                    compile_error!("Provide me")
                );
            }
        }

        //#endregion

        //#region "with-trinamic"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-trinamic")] {
                let trinamic_uart = compile_error!("Provide me");
            }
        }

        //#endregion

        //#region "with-motion"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-motion")] {

                let motion_pins = device::StepActuator {
                    #[cfg(any(feature = "with-x-axis", feature = "with-y-axis", feature = "with-z-axis", feature = "with-e-axis"))]
                    all_enable_pin: embassy_rp::gpio::Output::new(p.PIN_2, embassy_rp::gpio::Level::High),
                    #[cfg(all(feature = "with-endstops", feature = "with-x-axis"))]
                    x_endstop_pin: embassy_rp::gpio::Input::new(p.PIN_3, embassy_rp::gpio::Pull::Down),
                    #[cfg(all(feature = "with-endstops", feature = "with-y-axis"))]
                    y_endstop_pin: embassy_rp::gpio::Input::new(p.PIN_6, embassy_rp::gpio::Pull::Down),
                    #[cfg(all(feature = "with-endstops", feature = "with-z-axis"))]
                    z_endstop_pin: embassy_rp::gpio::Input::new(p.PIN_7, embassy_rp::gpio::Pull::Down),
                    #[cfg(all(feature = "with-endstops", feature = "with-e-axis"))]
                    e_endstop_pin: compile_error!("Provide me"),
                    #[cfg(feature = "with-x-axis")]
                    x_step_pin: embassy_rp::gpio::Output::new(p.PIN_8, embassy_rp::gpio::Level::Low),
                    #[cfg(feature = "with-y-axis")]
                    y_step_pin: embassy_rp::gpio::Output::new(p.PIN_9, embassy_rp::gpio::Level::Low),
                    #[cfg(feature = "with-z-axis")]
                    z_step_pin: embassy_rp::gpio::Output::new(p.PIN_10, embassy_rp::gpio::Level::Low),
                    #[cfg(feature = "with-e-axis")]
                    e_step_pin: compile_error!("Provide me"),
                    #[cfg(feature = "with-x-axis")]
                    x_dir_pin: embassy_rp::gpio::Output::new(p.PIN_11, embassy_rp::gpio::Level::Low),
                    #[cfg(feature = "with-y-axis")]
                    y_dir_pin: embassy_rp::gpio::Output::new(p.PIN_12, embassy_rp::gpio::Level::Low),
                    #[cfg(feature = "with-z-axis")]
                    z_dir_pin: embassy_rp::gpio::Output::new(p.PIN_13, embassy_rp::gpio::Level::Low),
                    #[cfg(feature = "with-e-axis")]
                    e_dir_pin: compile_error!("Provide me"),
                };
            }
        }

        //#endregion

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-ps-on")] {
                let ps_on = hwa::make_static_sync_controller!(
                    "PSOn",
                    types::PSOnMutexStrategy,
                    device::PsOnPin::new(p.PIN_14, embassy_rp::gpio::Level::Low)
                );
            }
        }

        hwa::HwiContext {
            sys_watch_dog : hwa::make_static_async_controller!(
                "WatchDogController",
                types::WatchDogMutexStrategy,
                watchdog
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
            ps_on,
            #[cfg(feature = "with-motion")]
            motion_pins,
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
            high_priority_core: p.CORE1,
        }
    }

    fn sys_reset() {
        cortex_m::peripheral::SCB::sys_reset();
    }

    fn sys_stop() {
        cortex_m::peripheral::SCB::sys_reset();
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
                    // From the actual system clock (the SysTick counts its cycles)
                    let reload: u32 = ((embassy_rp::clocks::clk_sys_freq() / Contract::STEP_PLANNER_CLOCK_FREQUENCY) - 1).max(1);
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
                    syst.clear_current();
                    syst.enable_counter();
                    syst.enable_interrupt();
                }
                hwa::info!("Ticker Resumed");
            }
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion-broadcast")] {

            /// The broadcast task runs alone on core 1, with its own executor: core 0 keeps the
            /// step ticker (its SysTick), the planner and the I/O
            type HighPriorityCore = embassy_rp::Peri<'static, embassy_rp::peripherals::CORE1>;

            fn launch_high_priotity<S: 'static + Sized + Send>(core: Self::HighPriorityCore, token: embassy_executor::SpawnToken<S>) -> Result<(),()>
            {
                /// The stack of core 1: the executor and the poll of the task (the task state is
                /// static)
                const CORE1_STACK_SIZE: usize = 4096;

                /// The spawn token goes to core 1, where it is spawned. It is not `Send` (it is
                /// meant for the spawner of its own executor), but it is only used there
                struct TokenHolder<S>(embassy_executor::SpawnToken<S>);
                unsafe impl<S> Send for TokenHolder<S> {}

                let holder = TokenHolder(token);
                let stack = hwa::make_static_ref!(
                    "Core1Stack",
                    embassy_rp::multicore::Stack<CORE1_STACK_SIZE>,
                    embassy_rp::multicore::Stack::new()
                );
                embassy_rp::multicore::spawn_core1(core, stack, move || {
                    // The whole holder is moved (not its non-Send field)
                    let holder = holder;
                    let executor = hwa::make_static_ref!(
                        "Core1Executor",
                        embassy_executor::Executor,
                        embassy_executor::Executor::new()
                    );
                    executor.run(move |spawner| spawner.spawn(holder.0))
                });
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
        #[unsafe(link_section = ".data.ram_func")]
        fn SysTick() {
            #[cfg(feature = "with-motion")]
            unsafe {
                do_tick();
            }
        }
    }
}
