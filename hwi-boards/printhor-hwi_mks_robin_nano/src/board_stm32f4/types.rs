use printhor_hwa_common as hwa;

//#region "General controllers lock types"
pub type EventBusPubSubMutexType = hwa::AsyncNoopMutexType;
pub type EventBusLockType = hwa::AsyncNoopMutexType;
//#endregion

//#region "HWI Shared controllers lock types"
pub type WatchDogLockType = hwa::AsyncNoopMutexType;
//#endregion

//#region "General controllers locking strategy customization"
pub type EventBusMutexStrategy = hwa::AsyncStandardStrategy<
    EventBusLockType,
    hwa::EventBusChannelController<EventBusPubSubMutexType>,
>;
pub type WatchDogMutexStrategy =
    hwa::AsyncStandardStrategy<WatchDogLockType, super::device::Watchdog>;
//#endregion

//#region "Shared controllers locking strategy customization"

cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-usb")] {
        pub type SerialUsbTxLockType = hwa::AsyncNoopMutexType;
        pub type SerialUsbTxMutexStrategy = hwa::AsyncStandardStrategy<SerialUsbTxLockType, super::device::SerialUsbSender>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-port-1")] {
        pub type SerialPort1TxLockType = hwa::AsyncNoopMutexType;
        pub type SerialPort1TxMutexStrategy = hwa::AsyncStandardStrategy<SerialPort1TxLockType, super::device::SerialPort1Tx>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-port-2")] {
        pub type SerialPort2TxLockType = hwa::AsyncNoopMutexType;
        pub type SerialPort2TxMutexStrategy = hwa::AsyncStandardStrategy<SerialPort2TxLockType, super::device::SerialPort2Tx>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-motion", feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))] {
        pub type DeferChannelMutexType = hwa::AsyncNoopMutexType;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-motion")] {
        pub type StepActuatorMutexType = hwa::SyncCsMutexType;
        pub type MotionSignalMutexType = hwa::AsyncNoopMutexType;
        pub type MotionRingBufferMutexType = hwa::AsyncNoopMutexType;
        pub type MotionConfigMutexType = hwa::AsyncCsMutexType;
        pub type MotionStatusMutexType = hwa::AsyncNoopMutexType;
        pub type MotionDriverMutexType = hwa::AsyncNoopMutexType;

        pub type StepActuatorMuxtexStrategy = hwa::SyncStandardStrategy<StepActuatorMutexType, super::device::StepActuator>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(all(feature = "with-motion", feature = "with-motion-broadcast"))] {
        pub type MotionBroadcastChannelMutexType = hwa::AsyncCsMutexType;

        pub type MotionSenderMutexType = I2cMutexType;

        pub type MotionSenderMutexStrategy = hwa::AsyncStandardStrategy<MotionSenderMutexType, super::device::MotionSender>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-eeprom")] {
        // Lock-free: the EEPROM is only used from the (single) executor of the GCode processing
        pub type EepromMutexStrategy = hwa::AsyncStandardStrategy<hwa::AsyncNoopMutexType, super::device::Eeprom>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-ps-on")] {
        pub type PSOnLockType = hwa::SyncNoopMutexType;
        pub type PSOnMutexStrategy = hwa::SyncStandardStrategy<PSOnLockType, super::device::PsOnPin>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-spi")] {
        pub type Spi1MutexType = hwa::AsyncNoopMutexType;
        pub type Spi1MutexStrategyType = hwa::AsyncHoldableStrategy<Spi1MutexType, super::device::Spi1>;
        //pub type Spi2MutexType = hwa::AsyncNoopMutexType;
        //pub type Spi2MutexStrategyType = hwa::AsyncHoldableStrategy<Spi1MutexType, super::device::Spi2>;
        pub type Spi3MutexType = hwa::AsyncNoopMutexType;
        pub type Spi3MutexStrategyType = hwa::AsyncHoldableStrategy<Spi3MutexType, super::device::Spi3>;

    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-sd-card")] {
        pub type SDCardBlockDevice = hwa::sd_card_spi::SPIAdapter<
            Spi3MutexStrategyType,
            super::device::SpiCardCSPin,
        >;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-print-job")] {
        pub type PrinterControllerSignalMutexType = hwa::AsyncNoopMutexType;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-i2c")] {
        pub type I2cMutexType = hwa::AsyncCsMutexType;
        pub type I2cMutexStrategyType = hwa::AsyncStandardStrategy<I2cMutexType, super::device::I2c>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-laser-or-spindle")] {
        pub type LaserMutexType = hwa::SyncCsMutexType;
        pub type LaserPwmMutexStrategy = hwa::SyncStandardStrategy<LaserMutexType, super::device::PwmLaser>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-probe")] {
        pub type ProbeMutexType = hwa::SyncCsMutexType;
        pub type ProbePwmMutexStrategy = hwa::SyncStandardStrategy<ProbeMutexType, super::device::PwmProbe>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature="with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))] {
        pub type HotEndHotBedAdcMutexType = hwa::AsyncCsMutexType;
        pub type HotEndHotBedAdcMutexStrategy = hwa::AsyncStandardStrategy<HotEndHotBedAdcMutexType, super::device::HotEndHotBedAdc>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature="with-hot-end")] {
        pub type HotEndAdcMutexStrategy = HotEndHotBedAdcMutexStrategy;
        pub type HotEndPwmMutexStrategy = hwa::SyncStandardStrategy<hwa::SyncCsMutexType, super::device::PwmHotEnd>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature="with-hot-bed")] {
        pub type HotBedAdcMutexStrategy = HotEndHotBedAdcMutexStrategy;
        pub type HotBedPwmMutexStrategy = hwa::SyncStandardStrategy<hwa::SyncCsMutexType, super::device::PwmHotBed>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-fan-layer", feature = "with-coolant", feature = "with-chamber", all(feature = "with-hot-end", multi_extruder)))] {
        /// TIM3 is shared by the layer fan and the coolant (or the chamber heater, or the hot-end
        /// of the second extruder), switched by the step executor (ISR): a critical section mutex
        pub type Tim3PwmMutexStrategy = hwa::SyncStandardStrategy<hwa::SyncCsMutexType, super::device::PwmTim3>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature="with-fan-layer")] {
        pub type FanLayerPwmMutexStrategy = Tim3PwmMutexStrategy;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature="with-coolant")] {
        pub type CoolantPwmMutexStrategy = Tim3PwmMutexStrategy;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature="with-chamber")] {
        pub type ChamberAdcMutexStrategy = HotEndHotBedAdcMutexStrategy;
        pub type ChamberPwmMutexStrategy = Tim3PwmMutexStrategy;
    }
}

cfg_if::cfg_if! {
    if #[cfg(all(feature="with-hot-end", multi_extruder))] {
        /// The hot-end of the second extruder: TH2 (ADC1) and HE1 (TIM3)
        pub type ExtraHotEndAdcMutexStrategy = HotEndHotBedAdcMutexStrategy;
        pub type ExtraHotEndPwmMutexStrategy = Tim3PwmMutexStrategy;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature="with-fan-extra-1")] {
        pub type FanExtra1PwmMutexStrategy = hwa::SyncStandardStrategy<hwa::SyncCsMutexType, super::device::PwmFanExtra1>;
    }
}
//#endregion
