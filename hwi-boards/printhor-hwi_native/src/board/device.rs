#[allow(unused)]
use printhor_hwa_common as hwa;
#[allow(unused)]
use crate::board as board;
#[allow(unused)]
use hwa::HwiContract;
#[allow(unused)]
use crate::simulation;

pub type WatchDog = board::mocked_peripherals::MockedWatchdog<'static, u8>;

cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-usb")] {
        // The HWI Device types
        pub type SerialUsbDevice = board::mocked_peripherals::MockedUartUnixSocket;
        pub type SerialUsbTx = board::mocked_peripherals::MockedUartNamedPipeTx;
        pub type SerialUsbRx = board::mocked_peripherals::MockedUartNamedPipeRxInputStream;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-port-1")] {
        // The HWI Device types
        pub type SerialPort1Device = board::mocked_peripherals::MockedUart;
        pub type SerialPort1Rx = board::mocked_peripherals::MockedUartRxInputStream<{crate::Contract::SERIAL_PORT1_RX_BUFFER_SIZE}>;
        pub type SerialPort1Tx = board::mocked_peripherals::MockedUartTx;
    }
}
cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-port-2")] {
        pub type SerialPort2Device = board::mocked_peripherals::MockedUartSink;
        pub type SerialPort2Rx = board::mocked_peripherals::MockedUartSinkRxInputStream;
        pub type SerialPort2Tx = board::mocked_peripherals::MockedUartSinkTx;

    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-spi")] {
        pub type Spi = board::mocked_peripherals::MockedSpi;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-i2c")] {
        pub type I2c = board::mocked_peripherals::MockedI2c;
    }
}


cfg_if::cfg_if! {
    if #[cfg(feature = "with-ps-on")] {
        pub type PsOnPin = board::mocked_peripherals::MockedIOPin;
    }
}

/// The motors pulsed in the same call to the actuator (at most X, Y and Z), stepped together by
/// the simulation (see [simulation::step_motors])
#[cfg(feature = "with-motion")]
struct Pulsed {
    motors: [simulation::Axis; simulation::NUM_AXES],
    len: usize,
}

#[cfg(feature = "with-motion")]
#[allow(dead_code)]
impl Pulsed {
    const fn new() -> Self {
        Self { motors: [simulation::Axis::X; simulation::NUM_AXES], len: 0 }
    }

    fn push(&mut self, motor: simulation::Axis) {
        self.motors[self.len] = motor;
        self.len += 1;
    }

    fn apply(&self) {
        if self.len > 0 {
            simulation::step_motors(&self.motors[..self.len]);
        }
    }
}

#[cfg(feature = "with-motion")]
pub struct StepActuator {
    pub x_enable_pin: board::mocked_peripherals::MockedIOPin,
    pub y_enable_pin: board::mocked_peripherals::MockedIOPin,
    pub z_enable_pin: board::mocked_peripherals::MockedIOPin,
    pub e_enable_pin: board::mocked_peripherals::MockedIOPin,

    #[cfg(feature = "with-endstops")]
    pub x_endstop_pin: board::mocked_peripherals::MockedIOPin,
    #[cfg(feature = "with-endstops")]
    pub y_endstop_pin: board::mocked_peripherals::MockedIOPin,
    #[cfg(feature = "with-endstops")]
    pub z_endstop_pin: board::mocked_peripherals::MockedIOPin,
    #[cfg(feature = "with-endstops")]
    pub e_endstop_pin: board::mocked_peripherals::MockedIOPin,

    pub x_step_pin: board::mocked_peripherals::MockedIOPin,
    pub y_step_pin: board::mocked_peripherals::MockedIOPin,
    pub z_step_pin: board::mocked_peripherals::MockedIOPin,
    pub e_step_pin: board::mocked_peripherals::MockedIOPin,

    pub x_dir_pin: board::mocked_peripherals::MockedIOPin,
    pub y_dir_pin: board::mocked_peripherals::MockedIOPin,
    pub z_dir_pin: board::mocked_peripherals::MockedIOPin,
    pub e_dir_pin: board::mocked_peripherals::MockedIOPin,

    /// The E motors of the extra extruders (`NUM_EXTRUDERS` > 1). The step pin of the selected
    /// extruder is the one in `e_step_pin`: [hwa::traits::StepActuatorTrait::select_extruder]
    /// swaps them, so the step pulses are not slower
    #[cfg(all(feature = "with-e-axis", multi_extruder))]
    pub extra_e_step_pins: [board::mocked_peripherals::MockedIOPin; hwa::NUM_EXTRUDERS - 1],
    #[cfg(all(feature = "with-e-axis", multi_extruder))]
    pub extra_e_dir_pins: [board::mocked_peripherals::MockedIOPin; hwa::NUM_EXTRUDERS - 1],
    #[cfg(all(feature = "with-e-axis", multi_extruder))]
    pub extra_e_enable_pins: [board::mocked_peripherals::MockedIOPin; hwa::NUM_EXTRUDERS - 1],
    /// The extruder whose step pin is in `e_step_pin`
    #[cfg(all(feature = "with-e-axis", multi_extruder))]
    pub active_extruder: u8,
}

#[cfg(feature = "with-motion")]
impl StepActuator {
    /// A step of the selected E motor in the simulation (with more than one extruder)
    #[cfg(all(feature = "with-e-axis", multi_extruder))]
    fn count_extruder_step(&self) {
        simulation::step_extruder(self.active_extruder, self.e_dir_pin.is_high());
    }
}

#[cfg(feature = "with-motion")]
impl hwa::traits::StepActuatorTrait for StepActuator {
    #[cfg(all(feature = "with-e-axis", multi_extruder))]
    fn select_extruder(&mut self, index: u8) {
        if index == self.active_extruder || index as usize >= hwa::NUM_EXTRUDERS {
            return;
        }
        // The step pin of the first extruder back in its place, then the one selected in E's
        if let Some(pin) = (self.active_extruder as usize).checked_sub(1).and_then(|i| self.extra_e_step_pins.get_mut(i)) {
            core::mem::swap(&mut self.e_step_pin, pin);
        }
        if let Some(pin) = (index as usize).checked_sub(1).and_then(|i| self.extra_e_step_pins.get_mut(i)) {
            core::mem::swap(&mut self.e_step_pin, pin);
        }
        self.active_extruder = index;
    }

    fn set_enabled(&mut self, _channels: hwa::CoordSel, _enabled: bool) {
        #[cfg(feature = "with-x-axis")]
        if _channels.contains(hwa::CoordSel::X) {
            if _enabled {
                self.x_enable_pin.set_low();
            }
            else {
                self.x_enable_pin.set_high();
            }
        }
        #[cfg(feature = "with-y-axis")]
        if _channels.contains(hwa::CoordSel::Y) {
            if _enabled {
                self.y_enable_pin.set_low();
            }
            else {
                self.y_enable_pin.set_high();
            }
        }
        #[cfg(feature = "with-z-axis")]
        if _channels.contains(hwa::CoordSel::Z) {
            if _enabled {
                self.z_enable_pin.set_low();
            }
            else {
                self.z_enable_pin.set_high();
            }
        }
        #[cfg(feature = "with-e-axis")]
        if _channels.contains(hwa::CoordSel::E) {
            if _enabled {
                self.e_enable_pin.set_low();
            }
            else {
                self.e_enable_pin.set_high();
            }
            // Every E motor (the selected one is already enabled)
            #[cfg(all(feature = "with-e-axis", multi_extruder))]
            for pin in self.extra_e_enable_pins.iter_mut() {
                match _enabled {
                    true => pin.set_low(),
                    false => pin.set_high(),
                }
            }
        }
    }

    fn set_forward_direction(&mut self, _channels: hwa::CoordSel, _mask: hwa::CoordSel) {
        #[cfg(feature = "with-x-axis")]
        if _mask.contains(hwa::CoordSel::X) {
            if _channels.contains(hwa::CoordSel::X) {
                self.x_dir_pin.set_high();
            }
            else {
                self.x_dir_pin.set_low();
            }
            simulation::set_direction(simulation::Axis::X, self.x_dir_pin.is_high());
        }
        #[cfg(feature = "with-y-axis")]
        if _mask.contains(hwa::CoordSel::Y) {
            if _channels.contains(hwa::CoordSel::Y) {
                self.y_dir_pin.set_high();
            }
            else {
                self.y_dir_pin.set_low();
            }
            simulation::set_direction(simulation::Axis::Y, self.y_dir_pin.is_high());
        }
        #[cfg(feature = "with-z-axis")]
        if _mask.contains(hwa::CoordSel::Z) {
            if _channels.contains(hwa::CoordSel::Z) {
                self.z_dir_pin.set_high();
            }
            else {
                self.z_dir_pin.set_low();
            }
            simulation::set_direction(simulation::Axis::Z, self.z_dir_pin.is_high());
        }
        #[cfg(feature = "with-e-axis")]
        if _mask.contains(hwa::CoordSel::E) {
            if _channels.contains(hwa::CoordSel::E) {
                self.e_dir_pin.set_high();
            }
            else {
                self.e_dir_pin.set_low();
            }
            // Every E motor (the selected one already points the right way)
            #[cfg(all(feature = "with-e-axis", multi_extruder))]
            for pin in self.extra_e_dir_pins.iter_mut() {
                match _channels.contains(hwa::CoordSel::E) {
                    true => pin.set_high(),
                    false => pin.set_low(),
                }
            }
        }
    }

    fn step_toggle(&mut self, _channels: hwa::CoordSel) {
        // The motors pulsed at once step together (see [simulation::step_motors])
        #[allow(unused_mut)]
        let mut pulsed = Pulsed::new();
        #[cfg(feature = "with-x-axis")]
        if _channels.contains(hwa::CoordSel::X) {
            self.x_step_pin.toggle();
            pulsed.push(simulation::Axis::X);
        }
        #[cfg(feature = "with-y-axis")]
        if _channels.contains(hwa::CoordSel::Y) {
            self.y_step_pin.toggle();
            pulsed.push(simulation::Axis::Y);
        }
        #[cfg(feature = "with-z-axis")]
        if _channels.contains(hwa::CoordSel::Z) {
            self.z_step_pin.toggle();
            pulsed.push(simulation::Axis::Z);
        }
        pulsed.apply();
        #[cfg(feature = "with-e-axis")]
        if _channels.contains(hwa::CoordSel::E) {
            self.e_step_pin.toggle();
            #[cfg(all(feature = "with-e-axis", multi_extruder))]
            self.count_extruder_step();
        }
    }

    fn step_high(&mut self, _channels: hwa::CoordSel) {
        // A step is the rising edge of the pulse. The motors pulsed at once step together (see
        // [simulation::step_motors])
        #[allow(unused_mut)]
        let mut pulsed = Pulsed::new();
        #[cfg(feature = "with-x-axis")]
        if _channels.contains(hwa::CoordSel::X) {
            if self.x_step_pin.is_low() {
                pulsed.push(simulation::Axis::X);
            }
            self.x_step_pin.set_high();
        }
        #[cfg(feature = "with-y-axis")]
        if _channels.contains(hwa::CoordSel::Y) {
            if self.y_step_pin.is_low() {
                pulsed.push(simulation::Axis::Y);
            }
            self.y_step_pin.set_high();
        }
        #[cfg(feature = "with-z-axis")]
        if _channels.contains(hwa::CoordSel::Z) {
            if self.z_step_pin.is_low() {
                pulsed.push(simulation::Axis::Z);
            }
            self.z_step_pin.set_high();
        }
        pulsed.apply();
        #[cfg(feature = "with-e-axis")]
        if _channels.contains(hwa::CoordSel::E) {
            #[cfg(all(feature = "with-e-axis", multi_extruder))]
            if self.e_step_pin.is_low() {
                self.count_extruder_step();
            }
            self.e_step_pin.set_high();
        }
    }

    fn step_low(&mut self, _channels: hwa::CoordSel) {
        #[cfg(feature = "with-x-axis")]
        if _channels.contains(hwa::CoordSel::X) {
            self.x_step_pin.set_low();
        }
        #[cfg(feature = "with-y-axis")]
        if _channels.contains(hwa::CoordSel::Y) {
            self.y_step_pin.set_low();
        }
        #[cfg(feature = "with-z-axis")]
        if _channels.contains(hwa::CoordSel::Z) {
            self.z_step_pin.set_low();
        }
        #[cfg(feature = "with-e-axis")]
        if _channels.contains(hwa::CoordSel::E) {
            self.e_step_pin.set_low();
        }
    }

    #[cfg(feature = "with-endstops")]
    fn endstop_triggered(&mut self, _channels: hwa::CoordSel) -> bool {
        #[allow(unused_mut)]
        let mut triggered = false;
        #[cfg(feature = "with-x-axis")]
        if _channels.contains(hwa::CoordSel::X) {
            if simulation::end_stop_active(simulation::Axis::X) {
                self.x_endstop_pin.set_high();
            } else {
                self.x_endstop_pin.set_low();
            }
            triggered |= self.x_endstop_pin.is_high();
        }
        #[cfg(feature = "with-y-axis")]
        if _channels.contains(hwa::CoordSel::Y) {
            if simulation::end_stop_active(simulation::Axis::Y) {
                self.y_endstop_pin.set_high();
            } else {
                self.y_endstop_pin.set_low();
            }
            triggered |= self.y_endstop_pin.is_high();
        }
        #[cfg(feature = "with-z-axis")]
        if _channels.contains(hwa::CoordSel::Z) {
            if simulation::end_stop_active(simulation::Axis::Z) {
                self.z_endstop_pin.set_high();
            } else {
                self.z_endstop_pin.set_low();
            }
            triggered |= self.z_endstop_pin.is_high();
        }
        #[cfg(feature = "with-e-axis")]
        if _channels.contains(hwa::CoordSel::E) {
            triggered |= self.e_endstop_pin.is_high();
        }
        triggered
    }
}

cfg_if::cfg_if! {
    if #[cfg(all(feature = "with-motion", feature = "with-motion-broadcast"))] {
        pub type MotionSender = board::mocked_peripherals::MockedI2c;
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-probe", feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber",
        feature = "with-laser-or-spindle", feature = "with-fan-layer", feature = "with-fan-extra-1",
        feature = "with-coolant"))] {

        pub type Pwm1 = board::mocked_peripherals::MockedPwm;
        //pub type Pwm2 = board::mocked_peripherals::MockedPwm;

    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))] {

        pub type Adc1 = board::mocked_peripherals::MockedAdc<u8>;
        //pub type Adc2 = board::mocked_peripherals::MockedAdc<u8>;

    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-probe")] {
        pub type ProbePwm = Pwm1;
        pub type ProbePwmChannel = <ProbePwm as hwa::traits::Pwm>::Channel;
    }
}
cfg_if::cfg_if! {
    if #[cfg(feature = "with-hot-end")] {
        //pub type HotEndAdc = Adc1;
        pub type HotEndAdcPin = board::mocked_peripherals::MockedIOPin;
        pub type HotEndPwm = Pwm1;
        pub type HotEndPwmChannel = <HotEndPwm as hwa::traits::Pwm>::Channel;

    }
}
cfg_if::cfg_if! {
    if #[cfg(feature = "with-hot-bed")] {
        //pub type HotBedAdc = Adc1;
        pub type HotBedAdcPin = board::mocked_peripherals::MockedIOPin;
        pub type HotBedPwm = Pwm1;
        pub type HotBedPwmChannel = <HotBedPwm as hwa::traits::Pwm>::Channel;

    }
}
cfg_if::cfg_if! {
    if #[cfg(feature = "with-chamber")] {
        pub type ChamberAdcPin = board::mocked_peripherals::MockedIOPin;
        pub type ChamberPwm = Pwm1;
        pub type ChamberPwmChannel = <ChamberPwm as hwa::traits::Pwm>::Channel;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-fan-layer")] {
        pub type FanLayerPwm = Pwm1;
        pub type FanLayerPwmChannel = <FanLayerPwm as hwa::traits::Pwm>::Channel;

    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-sd-card")] {
        pub type SDCardBlockDevice = board::mocked_peripherals::MockedSDCardBlockDevice;

    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-coolant")] {
        pub type CoolantPwm = Pwm1;
        pub type CoolantPwmChannel = <CoolantPwm as hwa::traits::Pwm>::Channel;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-laser-or-spindle")] {
        pub type LaserPwm = Pwm1;
        pub type LaserPwmChannel = <LaserPwm as hwa::traits::Pwm>::Channel;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-fan-extra-1")] {
        pub type FanExtra1Pwm = Pwm1;
        pub type FanExtra1PwmChannel = <FanExtra1Pwm as hwa::traits::Pwm>::Channel;

    }
}

#[cfg(feature = "with-eeprom")]
pub type Eeprom = board::mocked_peripherals::MockedEeprom;

#[cfg(feature = "with-trinamic")]
pub type TrinamicUart = board::mocked_peripherals::MockedTrinamicUart;

