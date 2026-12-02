//! Device definitions for the BTT SKR Pico V1.0 (RP2040)
#[allow(unused)]
use printhor_hwa_common as hwa;

cfg_if::cfg_if! {
    if #[cfg(feature="with-serial-port-1")] {
        /// UART0 on the Raspberry Pi header (TX: GPIO0, RX: GPIO1)
        pub type SerialPort1Tx = hwa::SerialTxWrapper<embassy_rp::uart::BufferedUartTx>;
        pub type SerialPort1Rx = super::io::serial_port_1::SerialPort1RxInputStream;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-eeprom")] {
        pub type Eeprom = super::io::eeprom::FlashEeprom;
    }
}

/// PS-ON: the RGB header (GPIO24), the board has no PS-ON connector
#[cfg(feature = "with-ps-on")]
pub type PsOnPin = embassy_rp::gpio::Output<'static>;

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed"))] {
        /// The ADC, shared by the hot-end (TH0: GPIO27, ADC1) and the bed (THB: GPIO26, ADC0)
        /// thermistors
        pub type HotEndHotBedAdc = super::io::adc::AdcWrapper;
        pub type HotEndHotBedAdcPin = embassy_rp::adc::Channel<'static>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-fan-layer", feature = "with-fan-extra-1", feature = "with-coolant"))] {
        /// The PWM slices of the power outputs, in this order (see [PWM_POWER_SLOTS]):
        /// FAN1 (GPIO17, slice 0 B), FAN2 (GPIO18, slice 1 A), the bed (HB: GPIO21, slice 2 B) and
        /// FAN3 (GPIO20, slice 2 A: the coolant), and the hot-end (HE: GPIO23, slice 3 B)
        pub type PwmPower = super::io::pwm::PwmBank<PWM_POWER_SLOTS>;
        pub const PWM_POWER_SLOTS: usize = 4;
        pub type PwmChannel = super::io::pwm::PwmBankChannel;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-hot-end")] {
        pub type HotEndAdcPin = HotEndHotBedAdcPin;
        pub type HotEndPwmChannel = PwmChannel;
        /// HE: GPIO23 (slice 3, channel B)
        pub const HOT_END_PWM_CHANNEL: PwmChannel = PwmChannel::b(3);
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-hot-bed")] {
        pub type HotBedAdcPin = HotEndHotBedAdcPin;
        pub type HotBedPwmChannel = PwmChannel;
        /// HB: GPIO21 (slice 2, channel B)
        pub const HOT_BED_PWM_CHANNEL: PwmChannel = PwmChannel::b(2);
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-fan-layer")] {
        pub type FanLayerPwmChannel = PwmChannel;
        /// FAN1: GPIO17 (slice 0, channel B)
        pub const FAN_LAYER_PWM_CHANNEL: PwmChannel = PwmChannel::b(0);
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-coolant")] {
        pub type CoolantPwmChannel = PwmChannel;
        /// FAN3: GPIO20 (slice 2, channel A, shared with the bed: same frequency)
        pub const COOLANT_PWM_CHANNEL: PwmChannel = PwmChannel::a(2);
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-laser-or-spindle")] {
        /// The laser TTL input: the RGB header, GPIO24 (slice 4, channel A), a bank of its own
        pub type PwmLaser = super::io::pwm::PwmBank<1>;
        pub type PwmLaserChannel = super::io::pwm::PwmBankChannel;
        pub const LASER_PWM_CHANNEL: PwmLaserChannel = PwmLaserChannel::a(0);
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-fan-extra-1")] {
        pub type FanExtra1PwmChannel = PwmChannel;
        /// FAN2: GPIO18 (slice 1, channel A)
        pub const FAN_EXTRA_1_PWM_CHANNEL: PwmChannel = PwmChannel::a(1);
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-probe")] {
        /// The servo signal of the probe header (BLTouch): GPIO29, slice 6 B, at 50 Hz
        pub type PwmServo = super::io::pwm::PwmBank<1>;
        pub type PwmProbeChannel = super::io::pwm::PwmBankChannel;
        pub const PROBE_PWM_CHANNEL: PwmProbeChannel = PwmProbeChannel::b(0);
    }
}

/// The heartbeat of the motion core (`with-motion-core`): a counter its executor advances every
/// [MOTION_CORE_HEARTBEAT_MS] (see `launch_motion_core`). 0: the motion core is not started
#[cfg(feature = "with-motion-core")]
pub static MOTION_CORE_HEARTBEAT: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

#[cfg(feature = "with-motion-core")]
pub const MOTION_CORE_HEARTBEAT_MS: u64 = 250;

/// Wraps the gap between the STM32 and the RP2040 watchdog APIs
pub struct WatchdogAdapter {
    inner: embassy_rp::watchdog::Watchdog,
    /// The heartbeat of the motion core at the previous feed
    #[cfg(feature = "with-motion-core")]
    last_heartbeat: u32,
}

impl WatchdogAdapter {
    pub fn new(peri: embassy_rp::Peri<'static, embassy_rp::peripherals::WATCHDOG>) -> Self {
        let mut inner = embassy_rp::watchdog::Watchdog::new(peri);
        // Paused while a debugger halts the cores (no effect without one)
        inner.pause_on_debug(true);
        Self {
            inner,
            #[cfg(feature = "with-motion-core")]
            last_heartbeat: 0,
        }
    }

    /// Whether the motion core is alive: its heartbeat advanced since the previous feed (or it is
    /// not started yet). The watchdog is fed from the main core, so a motion core stuck (or
    /// halted by a panic) would go unnoticed otherwise: it is not fed then, and resets the board
    #[cfg(feature = "with-motion-core")]
    fn motion_core_alive(&mut self) -> bool {
        let heartbeat = MOTION_CORE_HEARTBEAT.load(core::sync::atomic::Ordering::Relaxed);
        let alive = heartbeat == 0 || heartbeat != self.last_heartbeat;
        self.last_heartbeat = heartbeat;
        alive
    }
    #[inline(always)]
    pub fn unleash(&mut self) {
        self.inner.start(embassy_time::Duration::from_micros(
            <crate::Contract as hwa::HwiContract>::WATCHDOG_TIMEOUT_US as u64,
        ))
    }
    #[inline(always)]
    pub fn pet(&mut self) {
        #[cfg(feature = "with-motion-core")]
        if !self.motion_core_alive() {
            hwa::warn!("[watchdog] The motion core does not answer: not fed");
            return;
        }
        self.inner.feed(embassy_time::Duration::from_micros(
            <crate::Contract as hwa::HwiContract>::WATCHDOG_TIMEOUT_US as u64,
        ));
    }
}

pub type Watchdog = WatchdogAdapter;

//#region "Motion"

/// Whether the DIR signal of each axis is inverted (as Marlin's `INVERT_X_DIR`...): forward is DIR
/// high unless inverted. It depends on how each motor is wired. Overridable at build time
#[cfg(feature = "with-x-axis")]
#[const_env::env_item("INVERT_X_DIR")]
const INVERT_X_DIR: bool = false;
#[cfg(feature = "with-y-axis")]
#[const_env::env_item("INVERT_Y_DIR")]
const INVERT_Y_DIR: bool = false;
#[cfg(feature = "with-z-axis")]
#[const_env::env_item("INVERT_Z_DIR")]
const INVERT_Z_DIR: bool = false;
/// Forward (extrusion) is DIR low with the usual extruders (as the SKR Mini E3 and Klipper's
/// SKR Pico example)
#[cfg(feature = "with-e-axis")]
#[const_env::env_item("INVERT_E_DIR")]
const INVERT_E_DIR: bool = true;

cfg_if::cfg_if! {
    if #[cfg(feature = "with-motion")] {
        use embassy_rp::gpio::{Input, Output};
        use hwa::CoordSel;

        /// The stepper signals. The drivers are enabled with their EN pin low. The end-stops
        /// (pulled up) are triggered when high: a normally closed switch to ground that opens, or
        /// the BLTouch signal
        pub struct StepActuator {
            #[cfg(feature = "with-x-axis")]
            pub x_enable_pin: Output<'static>,
            #[cfg(feature = "with-y-axis")]
            pub y_enable_pin: Output<'static>,
            #[cfg(feature = "with-z-axis")]
            pub z_enable_pin: Output<'static>,
            #[cfg(feature = "with-e-axis")]
            pub e_enable_pin: Output<'static>,

            #[cfg(all(feature = "with-endstops", feature = "with-x-axis"))]
            pub x_endstop_pin: Input<'static>,
            #[cfg(all(feature = "with-endstops", feature = "with-y-axis"))]
            pub y_endstop_pin: Input<'static>,
            #[cfg(all(feature = "with-endstops", feature = "with-z-axis"))]
            pub z_endstop_pin: Input<'static>,
            #[cfg(all(feature = "with-endstops", feature = "with-e-axis"))]
            pub e_endstop_pin: Input<'static>,

            #[cfg(feature = "with-x-axis")]
            pub x_step_pin: Output<'static>,
            #[cfg(feature = "with-y-axis")]
            pub y_step_pin: Output<'static>,
            #[cfg(feature = "with-z-axis")]
            pub z_step_pin: Output<'static>,
            #[cfg(feature = "with-e-axis")]
            pub e_step_pin: Output<'static>,

            #[cfg(feature = "with-x-axis")]
            pub x_dir_pin: Output<'static>,
            #[cfg(feature = "with-y-axis")]
            pub y_dir_pin: Output<'static>,
            #[cfg(feature = "with-z-axis")]
            pub z_dir_pin: Output<'static>,
            #[cfg(feature = "with-e-axis")]
            pub e_dir_pin: Output<'static>,
        }

        #[inline(always)]
        fn set_enable(pin: &mut Output<'static>, enabled: bool) {
            // Active low
            pin.set_level((!enabled).into());
        }

        #[inline(always)]
        fn set_direction(pin: &mut Output<'static>, forward: bool, inverted: bool) {
            pin.set_level((forward != inverted).into());
        }

        impl hwa::traits::StepActuatorTrait for StepActuator {
            #[unsafe(link_section = ".data.ram_func")]
            fn set_enabled(&mut self, _channels: CoordSel, _enabled: bool) {
                #[cfg(feature = "with-x-axis")]
                if _channels.contains(CoordSel::X) {
                    set_enable(&mut self.x_enable_pin, _enabled);
                }
                #[cfg(feature = "with-y-axis")]
                if _channels.contains(CoordSel::Y) {
                    set_enable(&mut self.y_enable_pin, _enabled);
                }
                #[cfg(feature = "with-z-axis")]
                if _channels.contains(CoordSel::Z) {
                    set_enable(&mut self.z_enable_pin, _enabled);
                }
                #[cfg(feature = "with-e-axis")]
                if _channels.contains(CoordSel::E) {
                    set_enable(&mut self.e_enable_pin, _enabled);
                }
            }

            #[unsafe(link_section = ".data.ram_func")]
            fn set_forward_direction(&mut self, _channels: CoordSel, _mask: CoordSel) {
                #[cfg(feature = "with-x-axis")]
                if _mask.contains(CoordSel::X) {
                    set_direction(&mut self.x_dir_pin, _channels.contains(CoordSel::X), INVERT_X_DIR);
                }
                #[cfg(feature = "with-y-axis")]
                if _mask.contains(CoordSel::Y) {
                    set_direction(&mut self.y_dir_pin, _channels.contains(CoordSel::Y), INVERT_Y_DIR);
                }
                #[cfg(feature = "with-z-axis")]
                if _mask.contains(CoordSel::Z) {
                    set_direction(&mut self.z_dir_pin, _channels.contains(CoordSel::Z), INVERT_Z_DIR);
                }
                #[cfg(feature = "with-e-axis")]
                if _mask.contains(CoordSel::E) {
                    set_direction(&mut self.e_dir_pin, _channels.contains(CoordSel::E), INVERT_E_DIR);
                }
            }

            #[unsafe(link_section = ".data.ram_func")]
            fn step_toggle(&mut self, _channels: CoordSel) {
                #[cfg(feature = "with-x-axis")]
                if _channels.contains(CoordSel::X) {
                    self.x_step_pin.toggle();
                }
                #[cfg(feature = "with-y-axis")]
                if _channels.contains(CoordSel::Y) {
                    self.y_step_pin.toggle();
                }
                #[cfg(feature = "with-z-axis")]
                if _channels.contains(CoordSel::Z) {
                    self.z_step_pin.toggle();
                }
                #[cfg(feature = "with-e-axis")]
                if _channels.contains(CoordSel::E) {
                    self.e_step_pin.toggle();
                }
            }

            #[unsafe(link_section = ".data.ram_func")]
            fn step_high(&mut self, _channels: CoordSel) {
                #[cfg(feature = "with-x-axis")]
                if _channels.contains(CoordSel::X) {
                    self.x_step_pin.set_high();
                }
                #[cfg(feature = "with-y-axis")]
                if _channels.contains(CoordSel::Y) {
                    self.y_step_pin.set_high();
                }
                #[cfg(feature = "with-z-axis")]
                if _channels.contains(CoordSel::Z) {
                    self.z_step_pin.set_high();
                }
                #[cfg(feature = "with-e-axis")]
                if _channels.contains(CoordSel::E) {
                    self.e_step_pin.set_high();
                }
            }

            #[unsafe(link_section = ".data.ram_func")]
            fn step_low(&mut self, _channels: CoordSel) {
                #[cfg(feature = "with-x-axis")]
                if _channels.contains(CoordSel::X) {
                    self.x_step_pin.set_low();
                }
                #[cfg(feature = "with-y-axis")]
                if _channels.contains(CoordSel::Y) {
                    self.y_step_pin.set_low();
                }
                #[cfg(feature = "with-z-axis")]
                if _channels.contains(CoordSel::Z) {
                    self.z_step_pin.set_low();
                }
                #[cfg(feature = "with-e-axis")]
                if _channels.contains(CoordSel::E) {
                    self.e_step_pin.set_low();
                }
            }

            #[unsafe(link_section = ".data.ram_func")]
            #[cfg(feature = "with-endstops")]
            fn endstop_triggered(&mut self, _channels: CoordSel) -> bool {
                #[allow(unused_mut)]
                let mut triggered = false;
                #[cfg(feature = "with-x-axis")]
                if _channels.contains(CoordSel::X) {
                    triggered |= self.x_endstop_pin.is_high();
                }
                #[cfg(feature = "with-y-axis")]
                if _channels.contains(CoordSel::Y) {
                    triggered |= self.y_endstop_pin.is_high();
                }
                #[cfg(feature = "with-z-axis")]
                if _channels.contains(CoordSel::Z) {
                    triggered |= self.z_endstop_pin.is_high();
                }
                triggered
            }
        }
    }
}

//#endregion
