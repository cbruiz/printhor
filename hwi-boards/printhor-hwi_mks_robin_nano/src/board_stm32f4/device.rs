//! device definitions for {BOARD} ({MCU})

#[allow(unused)]
use printhor_hwa_common as hwa;

cfg_if::cfg_if! {
    if #[cfg(feature="with-serial-usb")] {
        pub type SerialUsbDriver = embassy_stm32::usb::Driver<'static, embassy_stm32::peripherals::USB_OTG_FS>;
        pub use crate::board::io::serial_usb::*;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature="with-serial-port-1")] {
        pub type SerialPort1Tx = hwa::SerialTxWrapper<embassy_stm32::usart::UartTx<'static, embassy_stm32::mode::Async>>;
        pub type SerialPort1Rx = super::io::serial_port_1::SerialPort1RxInputStream;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature="with-serial-port-2")] {
        pub type SerialPort2Tx = hwa::SerialTxWrapper<embassy_stm32::usart::UartTx<'static, embassy_stm32::mode::Async>>;
        pub type SerialPort2Rx = super::io::serial_port_2::SerialPort2RxInputStream;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature="with-trinamic")] {
        pub type TrinamicUart = crate::board::comm::trinamic::SingleWireSoftwareUart;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature="with-spi")] {
        pub type Spi1 = embassy_stm32::spi::Spi<'static, embassy_stm32::mode::Async, embassy_stm32::spi::mode::Master>;
        //pub type Spi2 = embassy_stm32::spi::Spi<'static, embassy_stm32::mode::Async, embassy_stm32::spi::mode::Master>;
        pub type Spi3 = embassy_stm32::spi::Spi<'static, embassy_stm32::mode::Async, embassy_stm32::spi::mode::Master>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-sd-card")] {
        pub type SpiCardCSPin = embassy_stm32::gpio::Output<'static>;
    }
}

#[cfg(any(feature = "with-sdio", feature = "sd-card-uses-sdio"))]
compile_error!("MKS Robin Nano V3.1: its SD card is on SPI (`sd-card-uses-spi`): no SDIO");

/// The laser PWM (TTL): the signal of the BLTouch / servo header, PA8 (TIM1_CH1), at 5 kHz
#[cfg(feature = "with-laser-or-spindle")]
pub type PwmLaser =
    embassy_stm32::timer::simple_pwm::SimplePwm<'static, embassy_stm32::peripherals::TIM1>;
#[cfg(feature = "with-laser-or-spindle")]
pub type PwmLaserChannel = embassy_stm32::timer::Channel;

/// The probe (BLTouch) servo: the signal of the BLTouch / servo header, PA8 (TIM1_CH1), at 50 Hz.
/// Its trigger goes to the Z- end-stop (PC8). The same header as the laser: one or the other
#[cfg(feature = "with-probe")]
pub type PwmProbe =
    embassy_stm32::timer::simple_pwm::SimplePwm<'static, embassy_stm32::peripherals::TIM1>;
#[cfg(feature = "with-probe")]
pub type PwmProbeChannel = embassy_stm32::timer::Channel;
#[cfg(all(feature = "with-probe", feature = "with-laser-or-spindle"))]
compile_error!("MKS Robin Nano: the probe (BLTouch) and the laser share the BLTouch / servo header (PA8, TIM1): enable one of `with-probe` or `with-laser-or-spindle`");

// Heaters, fans and thermistors (MKS Robin Nano V3.1 pinout):
//  TH1 (hot-end) PC1 ADC1 | TB (hot-bed) PC0 ADC1 | TH2 (chamber) PA2 ADC1
//  HE0 PE5 TIM9_CH1 | H-BED PA0 TIM5_CH1 | FAN2 PB1 TIM3_CH4 | FAN1 PC14 (no timer: on/off)
//  HE1 PB0 TIM3_CH3: the coolant or the chamber heater
#[cfg(all(feature = "with-chamber", feature = "with-coolant"))]
compile_error!("MKS Robin Nano V3.1: the chamber heater and the coolant share HE1 (PB0): enable one of `with-chamber` or `with-coolant`");
// The second extruder (`NUM_EXTRUDERS` 2): its hot-end is HE1 + TH2
#[cfg(all(multi_extruder, feature = "with-hot-end", feature = "with-chamber"))]
compile_error!("MKS Robin Nano V3.1: the hot-end of the second extruder and the chamber share HE1 (PB0) and TH2 (PA2): one extruder (`NUM_EXTRUDERS` 1) or no `with-chamber`");
#[cfg(all(multi_extruder, feature = "with-hot-end", feature = "with-coolant"))]
compile_error!("MKS Robin Nano V3.1: the hot-end of the second extruder and the coolant share HE1 (PB0): one extruder (`NUM_EXTRUDERS` 1) or no `with-coolant`");
cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))] {
        pub type HotEndHotBedAdc = super::io::adc::AdcWrapper<embassy_stm32::peripherals::ADC1>;
        pub type HotEndHotBedAdcPin = embassy_stm32::adc::AnyAdcChannel<'static, embassy_stm32::peripherals::ADC1>;
    }
}
cfg_if::cfg_if! {
    if #[cfg(feature = "with-hot-end")] {
        pub type PwmHotEnd = embassy_stm32::timer::simple_pwm::SimplePwm<'static, embassy_stm32::peripherals::TIM9>;
        pub type HotEndAdcPin = HotEndHotBedAdcPin;
        pub type HotEndPwmChannel = embassy_stm32::timer::Channel;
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
    if #[cfg(any(feature = "with-fan-layer", feature = "with-coolant", feature = "with-chamber", all(feature = "with-hot-end", multi_extruder)))] {
        /// TIM3 drives FAN2 (PB1, CH4: the layer fan) and HE1 (PB0, CH3: the coolant, the
        /// chamber heater or the hot-end of the second extruder)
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
    if #[cfg(feature = "with-chamber")] {
        pub type ChamberAdcPin = HotEndHotBedAdcPin;
        pub type ChamberPwmChannel = embassy_stm32::timer::Channel;
    }
}
cfg_if::cfg_if! {
    if #[cfg(all(feature = "with-hot-end", multi_extruder))] {
        pub type ExtraHotEndAdcPin = HotEndHotBedAdcPin;
        pub type ExtraHotEndPwmChannel = embassy_stm32::timer::Channel;
    }
}
cfg_if::cfg_if! {
    if #[cfg(feature = "with-fan-extra-1")] {
        pub type PwmFanExtra1 = super::io::OnOffPwm;
        pub type FanExtra1PwmChannel = ();
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-eeprom")] {
        /// On-board 24C32 (4KB) EEPROM on I2C1 (PB6: SCL, PB7: SDA)
        pub type EepromI2c = embassy_stm32::i2c::I2c<'static, embassy_stm32::mode::Async, embassy_stm32::i2c::Master>;
        pub type Eeprom = hwa::eeprom::At24c32<EepromI2c>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature="with-ps-on")] {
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

            /// The E1 socket (`NUM_EXTRUDERS` 2). The step pin of the selected extruder is the
            /// one in `e_step_pin`: [hwa::traits::StepActuatorTrait::select_extruder] swaps them,
            /// so the step pulses are not slower
            #[cfg(all(feature = "with-e-axis", multi_extruder))]
            pub e1_step_pin: embassy_stm32::gpio::Output<'static>,
            #[cfg(all(feature = "with-e-axis", multi_extruder))]
            pub e1_dir_pin: embassy_stm32::gpio::Output<'static>,
            #[cfg(all(feature = "with-e-axis", multi_extruder))]
            pub e1_enable_pin: embassy_stm32::gpio::Output<'static>,
            /// The extruder whose step pin is in `e_step_pin`
            #[cfg(all(feature = "with-e-axis", multi_extruder))]
            pub active_extruder: u8,
        }

        impl hwa::traits::StepActuatorTrait for StepActuator {
            #[cfg(all(feature = "with-e-axis", multi_extruder))]
            fn select_extruder(&mut self, index: u8) {
                if index != self.active_extruder && index < 2 {
                    core::mem::swap(&mut self.e_step_pin, &mut self.e1_step_pin);
                    self.active_extruder = index;
                }
            }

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
                        #[cfg(all(feature = "with-e-axis", multi_extruder))]
                        self.e1_enable_pin.set_low();
                    }
                    else {
                        let _ = self.e_enable_pin.set_high();
                        #[cfg(all(feature = "with-e-axis", multi_extruder))]
                        self.e1_enable_pin.set_high();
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
                        #[cfg(all(feature = "with-e-axis", multi_extruder))]
                        self.e1_dir_pin.set_high();
                    }
                    else {
                        let _ = self.e_dir_pin.set_low();
                        #[cfg(all(feature = "with-e-axis", multi_extruder))]
                        self.e1_dir_pin.set_low();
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