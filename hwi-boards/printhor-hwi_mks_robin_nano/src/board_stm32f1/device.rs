//! Device definitions for MKS Robin Nano V1.2 (STM32F103VET6)

#[allow(unused)]
use printhor_hwa_common as hwa;

cfg_if::cfg_if! {
    if #[cfg(feature="with-serial-usb")] {
        /// The USB port of the board: no native USB, a CH340 on USART3 (PB10: TX, PB11: RX)
        pub type SerialUsbTx = super::io::serial_usb::SerialUsbTx;
        pub type SerialUsbRx = super::io::serial_usb::SerialUsbInputStream;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-eeprom")] {
        /// I2C1 (PB6: SCL, PB7: SDA) of the EEPROM, with its 4.7K pull-ups on the board (R17, R18)
        pub type EepromI2c = embassy_stm32::i2c::I2c<'static, embassy_stm32::mode::Async, embassy_stm32::i2c::Master>;
        /// The settings (M500/M501): the AT24C16 of the board (U4, 2 KB), as Marlin's I2C EEPROM
        pub type Eeprom = hwa::eeprom::At24c16<EepromI2c>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature="with-serial-port-1")] {
        /// USART3 (PB10: TX, PB11: RX): the CH340 behind the USB port of the board
        pub type SerialPort1Tx = hwa::SerialTxWrapper<embassy_stm32::usart::UartTx<'static, embassy_stm32::mode::Async>>;
        pub type SerialPort1Rx = super::io::serial_port_1::SerialPort1RxInputStream;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature="with-serial-port-2")] {
        /// USART1 (PA9: TX, PA10: RX): the WiFi module header (ESP8266)
        pub type SerialPort2Tx = hwa::SerialTxWrapper<embassy_stm32::usart::UartTx<'static, embassy_stm32::mode::Async>>;
        pub type SerialPort2Rx = super::io::serial_port_2::SerialPort2RxInputStream;
    }
}

/// The UART of the TMC2209 drivers: a single-wire software UART per driver (see `comm::trinamic`)
#[cfg(feature = "with-trinamic")]
pub type TrinamicUart = crate::board::comm::trinamic::SingleWireSoftwareUart;

/// The laser PWM (TTL): the signal of the BLTouch / servo header, PA8 (TIM1_CH1), at 5 kHz
#[cfg(feature = "with-laser-or-spindle")]
pub type PwmLaser =
    embassy_stm32::timer::simple_pwm::SimplePwm<'static, embassy_stm32::peripherals::TIM1>;
#[cfg(feature = "with-laser-or-spindle")]
pub type PwmLaserChannel = embassy_stm32::timer::Channel;

/// The probe (BLTouch) servo: the signal of the BLTouch / servo header, PA8 (TIM1_CH1), at 50 Hz.
/// Its trigger goes to the Z- end-stop (PA11). The same header as the laser: one or the other
#[cfg(feature = "with-probe")]
pub type PwmProbe =
    embassy_stm32::timer::simple_pwm::SimplePwm<'static, embassy_stm32::peripherals::TIM1>;
#[cfg(feature = "with-probe")]
pub type PwmProbeChannel = embassy_stm32::timer::Channel;
#[cfg(all(feature = "with-probe", feature = "with-laser-or-spindle"))]
compile_error!("MKS Robin Nano V1.2: the probe (BLTouch) and the laser share the BLTouch / servo header (PA8, TIM1): enable one of `with-probe` or `with-laser-or-spindle`");

// Heaters, fans and thermistors (MKS Robin Nano V1.2 pinout, as Marlin's pins_MKS_ROBIN_NANO_common.h):
//  TH1 (hot-end) PC1 ADC1 | TB1 (hot-bed) PC0 ADC1
//  HEATER1 PC3 (no timer: software PWM) | HOT BED PA0 TIM5_CH1 | FAN PB1 TIM3_CH4 (Marlin's FAN0)
//  HEATER2 PB0 TIM3_CH3 (Marlin's FAN1 with a single hot-end: the extra fan, or the coolant)
cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed"))] {
        pub type HotEndHotBedAdc = super::io::adc::AdcWrapper<embassy_stm32::peripherals::ADC1>;
        pub type HotEndHotBedAdcPin = embassy_stm32::adc::AnyAdcChannel<'static, embassy_stm32::peripherals::ADC1>;
    }
}
cfg_if::cfg_if! {
    if #[cfg(feature = "with-hot-end")] {
        /// HEATER1 is on PC3, which has no timer on the F103: a software PWM (10 Hz)
        pub type PwmHotEnd = super::io::soft_pwm::SoftPwm;
        pub type HotEndAdcPin = HotEndHotBedAdcPin;
        pub type HotEndPwmChannel = ();
    }
}
cfg_if::cfg_if! {
    if #[cfg(feature = "with-hot-bed")] {
        pub type PwmHotBed = embassy_stm32::timer::simple_pwm::SimplePwm<'static, embassy_stm32::peripherals::TIM5>;
        pub type HotBedAdcPin = HotEndHotBedAdcPin;
        pub type HotBedPwmChannel = embassy_stm32::timer::Channel;
    }
}
cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-fan-layer", feature = "with-coolant", feature = "with-fan-extra-1"))] {
        /// TIM3 drives FAN (PB1, CH4: the layer fan) and HEATER2 (PB0, CH3: the extra fan or the coolant)
        pub type PwmTim3 = embassy_stm32::timer::simple_pwm::SimplePwm<'static, embassy_stm32::peripherals::TIM3>;
    }
}
cfg_if::cfg_if! {
    if #[cfg(feature = "with-fan-layer")] {
        pub type FanLayerPwmChannel = embassy_stm32::timer::Channel;
    }
}
cfg_if::cfg_if! {
    if #[cfg(feature = "with-coolant")] {
        pub type CoolantPwmChannel = embassy_stm32::timer::Channel;
    }
}
cfg_if::cfg_if! {
    if #[cfg(feature = "with-fan-extra-1")] {
        pub type FanExtra1PwmChannel = embassy_stm32::timer::Channel;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature="with-ps-on")] {
        /// PS-ON: PB2, the PW_OFF output of the MKS PWC power module header
        pub type PsOnPin = embassy_stm32::gpio::Output<'static>;
    }
}

pub type Watchdog =
    embassy_stm32::wdg::IndependentWatchdog<'static, embassy_stm32::peripherals::IWDG>;

cfg_if::cfg_if! {
    if #[cfg(feature = "with-motion")] {
        pub struct StepActuator {
            #[cfg(feature = "with-x-axis")]
            pub x_enable_pin: embassy_stm32::gpio::Output<'static>,
            #[cfg(feature = "with-y-axis")]
            pub y_enable_pin: embassy_stm32::gpio::Output<'static>,
            #[cfg(feature = "with-z-axis")]
            pub z_enable_pin: embassy_stm32::gpio::Output<'static>,
            #[cfg(feature = "with-e-axis")]
            pub e_enable_pin: embassy_stm32::gpio::Output<'static>,

            #[cfg(all(feature = "with-endstops", feature = "with-x-axis"))]
            pub x_endstop_pin: embassy_stm32::gpio::Input<'static>,
            #[cfg(all(feature = "with-endstops", feature = "with-y-axis"))]
            pub y_endstop_pin: embassy_stm32::gpio::Input<'static>,
            #[cfg(all(feature = "with-endstops", feature = "with-z-axis"))]
            pub z_endstop_pin: embassy_stm32::gpio::Input<'static>,
            #[cfg(all(feature = "with-endstops", feature = "with-e-axis"))]
            pub e_endstop_pin: embassy_stm32::gpio::Input<'static>,

            #[cfg(feature = "with-x-axis")]
            pub x_step_pin: embassy_stm32::gpio::Output<'static>,
            #[cfg(feature = "with-y-axis")]
            pub y_step_pin: embassy_stm32::gpio::Output<'static>,
            #[cfg(feature = "with-z-axis")]
            pub z_step_pin: embassy_stm32::gpio::Output<'static>,
            #[cfg(feature = "with-e-axis")]
            pub e_step_pin: embassy_stm32::gpio::Output<'static>,

            #[cfg(feature = "with-x-axis")]
            pub x_dir_pin: embassy_stm32::gpio::Output<'static>,
            #[cfg(feature = "with-y-axis")]
            pub y_dir_pin: embassy_stm32::gpio::Output<'static>,
            #[cfg(feature = "with-z-axis")]
            pub z_dir_pin: embassy_stm32::gpio::Output<'static>,
            #[cfg(feature = "with-e-axis")]
            pub e_dir_pin: embassy_stm32::gpio::Output<'static>,
        }

        impl hwa::traits::StepActuatorTrait for StepActuator {
            fn set_enabled(&mut self, _channels: hwa::CoordSel, _enabled: bool) {
                #[cfg(feature = "with-x-axis")]
                if _channels.contains(hwa::CoordSel::X) {
                    if _enabled {
                        let _ = self.x_enable_pin.set_low();
                    }
                    else {
                        let _ = self.x_enable_pin.set_high();
                    }
                }
                #[cfg(feature = "with-y-axis")]
                if _channels.contains(hwa::CoordSel::Y) {
                    if _enabled {
                        let _ = self.y_enable_pin.set_low();
                    }
                    else {
                        let _ = self.y_enable_pin.set_high();
                    }
                }
                #[cfg(feature = "with-z-axis")]
                if _channels.contains(hwa::CoordSel::Z) {
                    if _enabled {
                        let _ = self.z_enable_pin.set_low();
                    }
                    else {
                        let _ = self.z_enable_pin.set_high();
                    }
                }
                #[cfg(feature = "with-e-axis")]
                if _channels.contains(hwa::CoordSel::E) {
                    if _enabled {
                        let _ = self.e_enable_pin.set_low();
                    }
                    else {
                        let _ = self.e_enable_pin.set_high();
                    }
                }
            }

            fn set_forward_direction(&mut self, _channels: hwa::CoordSel, _mask: hwa::CoordSel) {
                #[cfg(feature = "with-x-axis")]
                if _mask.contains(hwa::CoordSel::X) {
                    if _channels.contains(hwa::CoordSel::X) {
                        let _ = self.x_dir_pin.set_high();
                    }
                    else {
                        let _ = self.x_dir_pin.set_low();
                    }
                }
                #[cfg(feature = "with-y-axis")]
                if _mask.contains(hwa::CoordSel::Y) {
                    if _channels.contains(hwa::CoordSel::Y)  {
                        let _ = self.y_dir_pin.set_high();
                    }
                    else {
                        let _ = self.y_dir_pin.set_low();
                    }
                }
                #[cfg(feature = "with-z-axis")]
                if _mask.contains(hwa::CoordSel::Z) {
                    if _channels.contains(hwa::CoordSel::Z)  {
                        let _ = self.z_dir_pin.set_high();
                    }
                    else {
                        let _ = self.z_dir_pin.set_low();
                    }
                }
                #[cfg(feature = "with-e-axis")]
                if _mask.contains(hwa::CoordSel::E) {
                    if _channels.contains(hwa::CoordSel::E)  {
                        let _ = self.e_dir_pin.set_high();
                    }
                    else {
                        let _ = self.e_dir_pin.set_low();
                    }
                }
            }

            fn step_toggle(&mut self, _channels: hwa::CoordSel) {
                #[cfg(feature = "with-x-axis")]
                if _channels.contains(hwa::CoordSel::X) {
                    let _ = self.x_step_pin.toggle();
                }
                #[cfg(feature = "with-y-axis")]
                if _channels.contains(hwa::CoordSel::Y) {
                    let _ = self.y_step_pin.toggle();
                }
                #[cfg(feature = "with-z-axis")]
                if _channels.contains(hwa::CoordSel::Z) {
                    let _ = self.z_step_pin.toggle();
                }
                #[cfg(feature = "with-e-axis")]
                if _channels.contains(hwa::CoordSel::E) {
                    let _ = self.e_step_pin.toggle();
                }
            }

            fn step_high(&mut self, _channels: hwa::CoordSel) {
                #[cfg(feature = "with-x-axis")]
                if _channels.contains(hwa::CoordSel::X) {
                    let _ = self.x_step_pin.set_high();
                }
                #[cfg(feature = "with-y-axis")]
                if _channels.contains(hwa::CoordSel::Y) {
                    let _ = self.y_step_pin.set_high();
                }
                #[cfg(feature = "with-z-axis")]
                if _channels.contains(hwa::CoordSel::Z) {
                    let _ = self.z_step_pin.set_high();
                }
                #[cfg(feature = "with-e-axis")]
                if _channels.contains(hwa::CoordSel::E) {
                    let _ = self.e_step_pin.set_high();
                }
            }

            fn step_low(&mut self, _channels: hwa::CoordSel) {
                #[cfg(feature = "with-x-axis")]
                if _channels.contains(hwa::CoordSel::X) {
                    let _ = self.x_step_pin.set_low();
                }
                #[cfg(feature = "with-y-axis")]
                if _channels.contains(hwa::CoordSel::Y) {
                    let _ = self.y_step_pin.set_low();
                }
                #[cfg(feature = "with-z-axis")]
                if _channels.contains(hwa::CoordSel::Z) {
                    let _ = self.z_step_pin.set_low();
                }
                #[cfg(feature = "with-e-axis")]
                if _channels.contains(hwa::CoordSel::E) {
                    let _ = self.e_step_pin.set_low();
                }
            }

            #[cfg(feature = "with-endstops")]
            fn endstop_triggered(&mut self, _channels: hwa::CoordSel) -> bool {
                #[allow(unused_mut)]
                let mut triggered = false;
                #[cfg(feature = "with-x-axis")]
                if _channels.contains(hwa::CoordSel::X) {
                    triggered |= self.x_endstop_pin.is_high();
                }
                #[cfg(feature = "with-y-axis")]
                if _channels.contains(hwa::CoordSel::Y) {
                    triggered |= self.y_endstop_pin.is_high();
                }
                #[cfg(feature = "with-z-axis")]
                if _channels.contains(hwa::CoordSel::Z) {
                    triggered |= self.z_endstop_pin.is_high();
                }
                triggered
            }

        }
    }
}