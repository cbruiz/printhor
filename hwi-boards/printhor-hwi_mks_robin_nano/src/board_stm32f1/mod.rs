//! HWI module for MKS Robin Nano V1.2
//!
//! STM32F103VET6: Cortex-M3 @ 72 MHz (no FPU), 512 KB of flash, 64 KB of RAM.
//! <https://github.com/embassy-rs/stm32-data-generated/blob/main/data/chips/STM32F103VE.json>
//!
//! The pinout follows Marlin's `pins_MKS_ROBIN_NANO_common.h`. The SD card is on SDIO
//! (`sd-card-uses-sdio`). Not on this board (the build stops with a message): native USB (its USB
//! port is a CH340 on serial port 1), SPI, EEPROM, I2C and a second fan. The TMC2209 drivers in UART
//! mode need a wire from each PDN_UART to a free pin (the sockets have no UART line: see the README).

use hwa::HwiContract;
use printhor_hwa_common as hwa;

pub(crate) mod comm;
pub(crate) mod device;
pub(crate) mod io;

// The motion on its own core needs a second core: the STM32F103 has one
#[cfg(feature = "with-motion-core")]
compile_error!("MKS Robin Nano V1.2: `with-motion-core` needs a dual-core MCU and the STM32F103 has a single core (only the SKR Pico implements it)");
pub(crate) mod types;

#[cfg(feature = "with-serial-usb")]
compile_error!("MKS Robin Nano V1.2: no native USB. Its USB port is a CH340 on USART3: use `with-serial-port-1`");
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
#[cfg(feature = "with-eeprom")]
compile_error!("MKS Robin Nano V1.2: the EEPROM is not implemented on this board yet");
#[cfg(feature = "with-i2c")]
compile_error!("MKS Robin Nano V1.2: I2C is not implemented on this board yet");
// PB0 (HEATER2) is FAN1 for Marlin with a single hot-end, and the coolant output here: one or the other
#[cfg(all(feature = "with-fan-extra-1", feature = "with-coolant"))]
compile_error!("MKS Robin Nano V1.2: the extra fan and the coolant share the HEATER2 output (PB0, Marlin's FAN1): enable one of `with-fan-extra-1` or `with-coolant`");
#[cfg(any(feature = "with-motion-broadcast", feature = "with-motion-anthropomorphic-kinematics", feature = "with-motion-delta-kinematics"))]
compile_error!("MKS Robin Nano V1.2: cartesian and Core-XY kinematics only");

#[global_allocator]
static HEAP: embedded_alloc::LlffHeap = embedded_alloc::LlffHeap::empty();

/// The channel of the M117 messages (the display): `serial-usb`, `serial-port-1`, `serial-port-2` or
/// `internal` (no port). Overridable at build time with the `DISPLAY_CHANNEL` environment variable.
/// The touch screen of the board is a parallel (FSMC) display: printhor does not drive it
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
            // Cartesian or Core-XY (the others stop the build above): the same mechanics
                    const DEFAULT_WORLD_SIZE_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_WORLD_SIZE_FU", x=220.0, y=220.0, z=220.0)
                    };

                    const DEFAULT_WORLD_CENTER_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_WORLD_CENTER_FU", x=100.0, y=100.0, z=100.0)
                    };

                    /// Tool to probe offset (`M851`): the probe (BLTouch) position relative to the
                    /// tool, as Marlin's `NOZZLE_TO_PROBE_OFFSET`. Zero by default (it depends on
                    /// the probe mount): measure it and set it at build time or with `M851` + `M500`
                    const DEFAULT_PROBE_OFFSET_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_PROBE_OFFSET_FU", x=0.0, y=0.0, z=0.0)
                    };

                    /// The homing feed rates of the fixed step rates the homing takes without them
                    /// (2000 steps/s on X/Y and 1000 steps/s on Z, the slow approaches a quarter):
                    /// 80 steps/mm on X/Y and 400 steps/mm on Z
                    const HOMING_FEED_RATE_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "HOMING_FEED_RATE_PS", x=25.0, y=25.0, z=2.5)
                    };

                    /// 40 kHz step clock: X/Y 300 mm/s is 24 kHz at 80 steps/mm, Z 10 mm/s is 4 kHz at
                    /// 400 steps/mm, E 50 mm/s is 4.7 kHz at 93 steps/mm
                    const DEFAULT_MAX_SPEED_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_SPEED_PS", x=500.0, y=500.0, z=100.0, e=300.0)
                    };

                    const DEFAULT_MAX_ACCEL_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_ACCEL_PS", x=3000.0, y=3000.0, z=100.0, e=3000.0)
                    };

                    const DEFAULT_MAX_JERK_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_JERK_PS", x=40000.0, y=40000.0, z=2000.0, e=200000.0)
                    };

                    const DEFAULT_TRAVEL_SPEED_PS: hwa::math::Real = const {
                        hwa::make_real!(env = "DEFAULT_TRAVEL_SPEED_PS", 150.0)
                    };

                    /// Full steps per mm with the usual mechanics of the printers with this board
                    /// (GT2 belt and 20T pulley, T8 lead screw, a geared extruder): 80, 400 and 93
                    /// steps/mm at 16 microsteps (the jumpers under the driver sockets)
                    const DEFAULT_UNITS_PER_WU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_UNITS_PER_WU", x=5.0, y=5.0, z=25.0, e=5.8125)
                    };

                    const DEFAULT_MICRO_STEPS_PER_AXIS: hwa::math::TVector<u16> = const {
                        hwa::make_vector!(env = "DEFAULT_MICRO_STEPS_PER_AXIS", x=8, y=8, z=8, e=4)
                    };

                    // The F103 has no FPU: the motion math is soft-float, as on the SKR Mini E3 (Cortex-M0+
                    // @ 64 MHz). Its step clock and sampling rates are the starting point here: 40 kHz
                    // and 125 Hz (see the board README)
                    #[const_env::env_item("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY")]
                    const MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY: u32 = 125;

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

            #[const_env::env_item("HOT_END_THERM_PULL_UP_RESISTANCE")]
            const HOT_END_THERM_PULL_UP_RESISTANCE: f32 = 4700.0;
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

    //#endregion

    //#region Locking strategies for shared devices/controllers/adaptors [...]
    type EventBusMutexStrategy = types::EventBusMutexStrategy;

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

        // 8 MHz crystal, PLL x9: 72 MHz. APB1 36 MHz (its maximum), APB2 72 MHz, ADC 12 MHz
        let mut config = embassy_stm32::Config::default();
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

        //#region "with-serial-port-1"

        // USART3 (PB10: TX, PB11: RX): the CH340 behind the USB port of the board
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-serial-port-1")] {

                embassy_stm32::bind_interrupts!(struct SerialPort1IRQs {
                    USART3 => embassy_stm32::usart::InterruptHandler<embassy_stm32::peripherals::USART3>;
                    DMA1_CHANNEL2 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH2>;
                    DMA1_CHANNEL3 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH3>;
                });

                let mut cfg = embassy_stm32::usart::Config::default();
                cfg.baudrate = Self::SERIAL_PORT1_BAUD_RATE;
                cfg.data_bits = embassy_stm32::usart::DataBits::DataBits8;
                cfg.stop_bits = embassy_stm32::usart::StopBits::STOP1;
                cfg.parity = embassy_stm32::usart::Parity::ParityNone;
                cfg.detect_previous_overrun = true;

                let (serial_port_1_tx_device, serial_port_1_rx_device) = embassy_stm32::usart::Uart::new(
                    p.USART3, p.PB11, p.PB10,
                    p.DMA1_CH2, p.DMA1_CH3, SerialPort1IRQs,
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

        //#region "with-trinamic"

        // TMC2209 in UART mode: the sockets of the V1.2 have no UART line, so the PDN_UART pin of
        // each driver is wired to a free pin of the board (one wire per driver, every driver at
        // address 0), as the single-wire software UART of the V3.1:
        //
        // | Driver | Pin  | Where on the board                       |
        // |--------|------|------------------------------------------|
        // | X      | PA6  | E1 socket, STEP (E1 is not supported)    |
        // | Y      | PA1  | E1 socket, DIR                           |
        // | Z      | PA3  | E1 socket, EN                            |
        // | E0     | PE6  | MT_DET2 header (Marlin's second runout)   |
        //
        // None of them is a function of Marlin with one extruder: the E1 socket and the runout
        // sensor of the second one (MT_DET1, PA4, is left to the filament runout sensor)
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-trinamic")] {
                let trinamic_uart = device::TrinamicUart::new(
                    Self::TRINAMIC_UART_BAUD_RATE,
                    #[cfg(feature = "with-x-axis")]
                    comm::trinamic::AnyPinWrapper(embassy_stm32::gpio::Flex::new(p.PA6)),
                    #[cfg(feature = "with-y-axis")]
                    comm::trinamic::AnyPinWrapper(embassy_stm32::gpio::Flex::new(p.PA1)),
                    #[cfg(feature = "with-z-axis")]
                    comm::trinamic::AnyPinWrapper(embassy_stm32::gpio::Flex::new(p.PA3)),
                    #[cfg(feature = "with-e-axis")]
                    comm::trinamic::AnyPinWrapper(embassy_stm32::gpio::Flex::new(p.PE6)),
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
                    y_endstop_pin: embassy_stm32::gpio::Input::new(p.PA12, embassy_stm32::gpio::Pull::Down),
                    #[cfg(all(feature = "with-endstops", feature = "with-z-axis"))]
                    z_endstop_pin: embassy_stm32::gpio::Input::new(p.PA11, embassy_stm32::gpio::Pull::Down),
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
