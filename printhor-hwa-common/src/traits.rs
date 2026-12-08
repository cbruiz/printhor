//! The printhor traits (Work In Progress).
//! This module expects to define or re-export all the HWI devices interfaces shall satisfy
#[allow(unused)]
use crate as hwa;

cfg_if::cfg_if! {
    if #[cfg(any(
        feature = "with-serial-usb",
        feature = "with-serial-port-1",
        feature = "with-serial-port-2",
        feature = "with-sd-card",
    ))] {
        pub use async_gcode::ByteStream as GCodeByteStream;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-motion")] {
        pub trait StepActuatorTrait {
            fn enable_all_steppers(&mut self) {
                self.set_enabled(hwa::CoordSel::all_axis(), true)
            }
            #[cfg(feature = "with-x-axis")]
            fn enable_x_stepper(&mut self) {
                self.set_enabled(hwa::CoordSel::X, true)
            }
            #[cfg(feature = "with-y-axis")]
            fn enable_y_stepper(&mut self) {
                self.set_enabled(hwa::CoordSel::Y, true)
            }
            #[cfg(feature = "with-z-axis")]
            fn enable_z_stepper(&mut self) {
                self.set_enabled(hwa::CoordSel::Z, true)
            }
            #[cfg(feature = "with-e-axis")]
            fn enable_e_stepper(&mut self) {
                self.set_enabled(hwa::CoordSel::E, true)
            }
            #[cfg(feature = "with-x-axis")]
            fn disable_x_stepper(&mut self) {
                self.set_enabled(hwa::CoordSel::X, false)
            }
            #[cfg(feature = "with-y-axis")]
            fn disable_y_stepper(&mut self) {
                self.set_enabled(hwa::CoordSel::Y, false)
            }
            #[cfg(feature = "with-z-axis")]
            fn disable_z_stepper(&mut self) {
                self.set_enabled(hwa::CoordSel::Z, false)
            }
            #[cfg(feature = "with-e-axis")]
            fn disable_e_stepper(&mut self) {
                self.set_enabled(hwa::CoordSel::E, false)
            }
            fn disable_all_steppers(&mut self) {
                self.set_enabled(hwa::CoordSel::all_axis(), false)
            }

            fn disable(&mut self, channels: hwa::CoordSel)
            {
                self.set_enabled(channels, false)
            }

            /// The E motor the steps of E go to from now on (`T<n>`, 0 to `NUM_EXTRUDERS` - 1):
            /// called with the motion stopped, so the step pulses are not slower with more
            /// extruders (the board keeps the pin of the selected motor where the one of E is).
            /// [Self::set_enabled] and [Self::set_forward_direction] of E apply to every E
            /// motor: the selected one is already enabled and pointing the right way
            #[cfg(all(feature = "with-e-axis", multi_extruder))]
            fn select_extruder(&mut self, index: u8);

            fn set_enabled(&mut self, _channels: hwa::CoordSel, _enabled: bool);
            fn set_forward_direction(&mut self, _channels: hwa::CoordSel, _mask: hwa::CoordSel);
            fn step_toggle(&mut self, _channels: hwa::CoordSel);
            fn step_high(&mut self, _channels: hwa::CoordSel);
            fn step_low(&mut self, _channels: hwa::CoordSel);
            /// Whether the end-stop of any of the axes is triggered (only with end-stops: the boards
            /// neither take nor read their pins without them)
            #[cfg(feature = "with-endstops")]
            fn endstop_triggered(&mut self, _channels: hwa::CoordSel) -> bool;
        }
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-trinamic")] {
        pub trait TrinamicUartTrait {
            /// Selects the TMC stepper to address given coordinate axis.
            ///
            /// Normally, single uart is shared for all them. However, if more than one is needed, this
            /// method selects the one active
            fn select_stepper_of_axis(&mut self, _channel: hwa::CoordSel) -> Result<(), ()> {
                Ok(())
            }
            /// The driver addressed as E from now on (`NUM_EXTRUDERS` > 1): the one of the
            /// extruder `index` (0 to `NUM_EXTRUDERS` - 1), each extruder its own driver. Only to
            /// configure them, one after the other (the steps go to the selected motor, see
            /// [StepActuatorTrait::select_extruder])
            #[cfg(all(feature = "with-e-axis", multi_extruder))]
            fn select_extruder_driver(&mut self, index: u8) -> Result<(), ()>;
            /// Gets the TMC Adddress of given coordinate axis
            fn get_tmc_address(&self, _channel: hwa::CoordSel) -> Result<u8, ()>;
            fn read_until_idle(&mut self, buffer: &mut [u8]) -> impl core::future::Future<Output=Result<usize, hwa::uart::SerialError>>;
            fn write(&mut self,buffer: &[u8]) -> impl core::future::Future<Output=Result<(), hwa::uart::SerialError>>;
            fn flush(&mut self) -> impl core::future::Future<Output=Result<(), hwa::uart::SerialError>>;
        }


    }
}

cfg_if::cfg_if! {
    if #[cfg(any(
        feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber",
        feature = "with-fan-layer", feature="with-fan-extra-1", feature = "with-coolant",
        feature = "with-laser-or-spindle", feature = "with-probe"
    ))] {
        pub use embedded_hal_0::Pwm;
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))] {

        /// A work in progress unified trait for `ADC`s
        pub trait UnifiedAdc16 {

            type VRefPin;
            type SamplePin;

            /// The voltage of the ADC reference (VDDA or VREF+: the full scale of a sample), in
            /// millivolts, measured through the internal reference of the MCU and its factory
            /// calibration (see [crate::reference_mv_from_vrefint]). `Err(())` when the board cannot
            /// measure it (no internal reference, or no calibration of it): the nominal one of the
            /// contract is then assumed (`*_ADC_V_REF_DEFAULT_MV`). The resistance of a thermistor
            /// does not depend on it (it is ratiometric): only the voltages reported do.
            fn read_reference_mv(&mut self) -> impl core::future::Future<Output = Result<u16, ()>> {
                async {
                    Err(())
                }
            }

            /// A 12-bit sample (0 to 4095) of the pin, averaged as the board does
            fn read_adc(&mut self, pin: &mut Self::SamplePin) -> impl core::future::Future<Output = u16>;
        }
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-sd-card")] {
        pub use embedded_sdmmc::BlockDevice as SDBlockDevice;
        /// The types of a block device (for the board crates implementing one, e.g. over SDIO)
        pub use embedded_sdmmc::{Block, BlockCount, BlockIdx};

        pub trait AsyncSDBlockDevice: embedded_sdmmc::BlockDevice {
            /// What [Self::do_lock] yields and [Self::do_hold] keeps (e.g. the guard of the SPI bus)
            type Lock;
            /// Retains the device (e.g. its SPI bus) in two steps: since embedded-sdmmc 0.10 the
            /// device is only reachable inside `VolumeManager::device(|d| ..)`, so this future
            /// must not borrow `self` (it is awaited after that borrow ends), and the lock it
            /// yields is then kept by the device itself with [Self::do_hold].
            fn do_lock(&self) -> impl core::future::Future<Output = Option<Self::Lock>> + use<Self>;
            /// Keeps the lock taken by [Self::do_lock] until [Self::do_release]
            fn do_hold(&self, lock: Self::Lock) -> Result<(), ()>;
            fn do_release(&self) -> Result<(), ()>;
            /// Forgets the card state, so that the next access initializes the card again (a card
            /// inserted, replaced or not ready when the firmware started). No-op by default.
            fn reset_card(&mut self) {}
            /// Whether an access failed since the last call (and forgets it): the card may have
            /// been taken out, or replaced. The volume opened on it is then stale, and is opened
            /// again (see `SDStateManager::recover`). `false` by default.
            fn take_fault(&mut self) -> bool {
                false
            }
            /// While offline, every access fails at once, without reaching the card nor noting a
            /// fault. The volume is closed offline: embedded-sdmmc would write the FSInfo sector of
            /// a FAT32 volume, and the card may be another one by then (see
            /// `SDStateManager::close_volume`). Not defaulted: a device that ignored it could write
            /// the FSInfo of a card taken out on the one put in its place
            fn set_offline(&mut self, offline: bool);
        }
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-eeprom")] {
        /// Errors of an [AsyncEeprom] device
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        #[cfg_attr(feature = "with-defmt", derive(defmt::Format))]
        pub enum EepromError {
            /// The access goes beyond the capacity of the device
            OutOfBounds,
            /// The device did not answer (or answered with an error)
            Bus,
            /// The device did not finish an internal write cycle in time
            Timeout,
        }

        /// A non-volatile byte-addressable memory (EEPROM or alike), used to persist the settings
        /// (M500/M501).
        ///
        /// Boards with such a memory implement this trait (see [crate::eeprom::I2cEeprom24x] for
        /// the common I2C 24Cxx chips) and export it through
        /// [crate::HwiContract::EepromMutexStrategy]. Every operation is async: the bus transfers
        /// and the internal write cycles never block the executor.
        pub trait AsyncEeprom {
            /// The capacity of the memory in bytes
            fn capacity(&self) -> usize;

            /// Reads `buffer.len()` bytes starting at `offset`
            fn read(&mut self, offset: usize, buffer: &mut [u8]) -> impl core::future::Future<Output = Result<(), EepromError>>;

            /// Writes `data` starting at `offset`. Implementations should skip the unchanged
            /// regions to reduce the wear and the latency.
            fn write(&mut self, offset: usize, data: &[u8]) -> impl core::future::Future<Output = Result<(), EepromError>>;
        }
    }
}

#[cfg(test)]
mod coverage_tests;
