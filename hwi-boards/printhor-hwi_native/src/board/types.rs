use printhor_hwa_common as hwa;

cfg_if::cfg_if! {
    if #[cfg(feature = "with-motion-core")] {
        /// The controllers are shared by both executors (the motion core's thread and the main
        /// one, see `Contract::launch_motion_core`): critical section mutexes, as the RP2040
        pub type AsyncSharedMutexType = hwa::AsyncCsMutexType;
        // Only the power supply pin locks synchronously
        #[cfg(feature = "with-ps-on")]
        pub type SyncSharedMutexType = hwa::SyncCsMutexType;
    }
    else {
        /// A single executor: no locking needed
        pub type AsyncSharedMutexType = hwa::AsyncNoopMutexType;
        // Only the power supply pin locks synchronously
        #[cfg(feature = "with-ps-on")]
        pub type SyncSharedMutexType = hwa::SyncNoopMutexType;
    }
}

//#region "General controllers lock types"
pub type EventBusPubSubMutexType = AsyncSharedMutexType;
pub type EventBusLockType = AsyncSharedMutexType;
//#endregion

//#region "HWI Shared controllers lock types"
pub type WatchDogLockType = AsyncSharedMutexType;

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-motion", feature = "with-hot-end", feature="with-hot-bed", feature = "with-chamber"))] {
        pub type DeferChannelMutexType = AsyncSharedMutexType;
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
    if #[cfg(feature = "with-serial-usb")] {
        pub type SerialUsbTxLockType = AsyncSharedMutexType;
    }
}
cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-port-1")] {
        pub type SerialPort1TxLockType = AsyncSharedMutexType;
    }
}
cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-port-2")] {
        pub type SerialPort2TxLockType = AsyncSharedMutexType;
    }
}
cfg_if::cfg_if! {
    if #[cfg(feature = "with-motion")] {
        pub type StepActuatorMutexType = hwa::SyncCsMutexType;
        pub type MotionRingBufferMutexType = AsyncSharedMutexType;
        pub type MotionSignalMutexType = AsyncSharedMutexType;
        pub type MotionConfigMutexType = hwa::AsyncCsMutexType;
        pub type MotionStatusMutexType = AsyncSharedMutexType;
        pub type MotionDriverMutexType = AsyncSharedMutexType;
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-probe", feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber",
        feature = "with-laser-or-spindle", feature = "with-fan-layer", feature = "with-fan-extra-1",
        feature = "with-coolant"))] {
        /// A critical section mutex: the fans and the laser are also switched by the step
        /// executor (the ticker thread), when it reaches the tool actions queued with the motion
        pub type Pwm1LockType = hwa::SyncCsMutexType;
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))] {
        pub type Adc1LockType = AsyncSharedMutexType;
    }
}

//#endregion

//#region "General controllers locking strategy customization"
pub type EventBusMutexStrategy = hwa::AsyncStandardStrategy<EventBusLockType, hwa::EventBusChannelController<EventBusPubSubMutexType>>;
pub type WatchDogMutexStrategy = hwa::AsyncStandardStrategy<WatchDogLockType, super::device::WatchDog>;
//#endregion

//#region "Shared controllers locking strategy customization"

cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-usb")] {
        pub type SerialUsbTxMutexStrategy = hwa::AsyncStandardStrategy<SerialUsbTxLockType, super::device::SerialUsbTx>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-port-1")] {
        pub type SerialPort1TxMutexStrategy = hwa::AsyncStandardStrategy<SerialPort1TxLockType, super::device::SerialPort1Tx>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-port-2")] {
        pub type SerialPort2TxMutexStrategy = hwa::AsyncStandardStrategy<SerialPort2TxLockType, super::device::SerialPort2Tx>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-spi")] {
        pub type Spi1MutexType = AsyncSharedMutexType;
        pub type Spi1MutexStrategyType = hwa::AsyncHoldableStrategy<Spi1MutexType, super::device::Spi>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-i2c")] {
        pub type I2cMutexType = hwa::AsyncCsMutexType;
        pub type I2cMotionMutexStrategy = hwa::AsyncStandardStrategy<I2cMutexType, super::device::I2c>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-motion")] {
        pub type StepActuatorMutexStrategy = hwa::SyncStandardStrategy<StepActuatorMutexType, super::device::StepActuator>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-ps-on")] {
        pub type PSOnLockType = SyncSharedMutexType;
        pub type PSOnMutexStrategy = hwa::SyncStandardStrategy<PSOnLockType, super::device::PsOnPin>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-probe", feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber",
        feature = "with-laser-or-spindle", feature = "with-fan-layer", feature = "with-fan-extra-1",
        feature = "with-coolant"))] {
        pub type Pwm1MutexStrategy = hwa::SyncStandardStrategy<Pwm1LockType, super::device::Pwm1>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-probe")] {
        pub type ProbeMutexStrategy = Pwm1MutexStrategy;
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))] {
        pub type Adc1MutexStrategy = hwa::AsyncStandardStrategy<Adc1LockType, super::device::Adc1>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-hot-end")] {
        pub type HotEndAdcMutexStrategy = Adc1MutexStrategy;
        pub type HotEndPwmMutexStrategy = Pwm1MutexStrategy;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-hot-bed")] {
        pub type HotBedAdcMutexStrategy = Adc1MutexStrategy;
        pub type HotBedPwmMutexStrategy = Pwm1MutexStrategy;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-chamber")] {
        pub type ChamberAdcMutexStrategy = Adc1MutexStrategy;
        pub type ChamberPwmMutexStrategy = Pwm1MutexStrategy;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-fan-layer")] {
        pub type FanLayerPwmMutexStrategy = Pwm1MutexStrategy;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-sd-card")] {
        pub type SDCardBlockDevice = super::device::SDCardBlockDevice;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-eeprom")] {
        // Lock-free: the EEPROM is only used from the (single) executor of the GCode processing
        pub type EepromMutexStrategy = hwa::AsyncStandardStrategy<AsyncSharedMutexType, super::device::Eeprom>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-print-job")] {
        pub type PrinterControllerSignalMutexType = AsyncSharedMutexType;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-laser-or-spindle")] {
        pub type LaserPwmMutexStrategy = Pwm1MutexStrategy;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-fan-extra-1")] {
        pub type FanExtra1PwmMutexStrategy = Pwm1MutexStrategy;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-coolant")] {
        pub type CoolantPwmMutexStrategy = Pwm1MutexStrategy;
    }
}

//#endregion