//! Types for the BTT SKR Pico V1.0 (RP2040)
use printhor_hwa_common as hwa;

cfg_if::cfg_if! {
    if #[cfg(feature = "with-motion-core")] {
        /// The controllers are shared by both cores (the motion on core 1, the rest on core 0):
        /// critical section mutexes (an RP2040 hardware spinlock with the interrupts masked)
        pub type AsyncSharedMutexType = hwa::AsyncCsMutexType;
    }
    else {
        /// A single core and a single executor: no locking needed
        pub type AsyncSharedMutexType = hwa::AsyncNoopMutexType;
    }
}

//#region "General controllers lock types"
pub type EventBusPubSubMutexType = AsyncSharedMutexType;
pub type EventBusLockType = AsyncSharedMutexType;
//#endregion

//#region "HWI Shared controllers lock types"
pub type WatchDogLockType = AsyncSharedMutexType;
//#endregion

//#region "General controllers locking strategy customization"
pub type EventBusMutexStrategy = hwa::AsyncStandardStrategy<EventBusLockType, hwa::EventBusChannelController<EventBusPubSubMutexType>>;
pub type WatchDogMutexStrategy = hwa::AsyncStandardStrategy<WatchDogLockType, super::device::Watchdog>;
//#endregion

//#region "Shared controllers locking strategy customization"

cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-usb")] {
        pub type SerialUsbTxLockType = AsyncSharedMutexType;
        pub type SerialUsbTxMutexStrategy = hwa::AsyncStandardStrategy<SerialUsbTxLockType, super::io::serial_usb::SerialUsbSender>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-port-1")] {
        pub type SerialPort1TxLockType = AsyncSharedMutexType;
        pub type SerialPort1TxMutexStrategy = hwa::AsyncStandardStrategy<SerialPort1TxLockType, super::device::SerialPort1Tx>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-motion", feature = "with-hot-end", feature = "with-hot-bed"))] {
        pub type DeferChannelMutexType = AsyncSharedMutexType;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-motion")] {
        pub type StepActuatorMutexType = hwa::SyncCsMutexType;
        pub type MotionSignalMutexType = AsyncSharedMutexType;
        pub type MotionRingBufferMutexType = AsyncSharedMutexType;
        pub type MotionConfigMutexType = hwa::AsyncCsMutexType;
        pub type MotionStatusMutexType = AsyncSharedMutexType;
        pub type MotionDriverMutexType = AsyncSharedMutexType;

        pub type StepActuatorMuxtexStrategy = hwa::SyncStandardStrategy<StepActuatorMutexType, super::device::StepActuator>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-trinamic")] {
        pub type TrinamicUartDevice = super::io::trinamic::TrinamicUartWrapper;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-ps-on")] {
        // A critical section: shared with the motion core (dual core)
        pub type PSOnLockType = hwa::SyncCsMutexType;
        pub type PSOnMutexStrategy = hwa::SyncStandardStrategy<PSOnLockType, super::device::PsOnPin>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-eeprom")] {
        // Lock-free: the settings are only stored/retrieved from the (single) executor of the GCode
        // processing
        pub type EepromMutexStrategy = hwa::AsyncStandardStrategy<AsyncSharedMutexType, super::device::Eeprom>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-laser-or-spindle")] {
        /// Switched by the step executor (ISR) along the motion: critical section mutex
        pub type LaserMutexType = hwa::SyncCsMutexType;
        pub type LaserPwmMutexStrategy = hwa::SyncStandardStrategy<LaserMutexType, super::device::PwmLaser>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-probe")] {
        /// The servo (BLTouch) PWM is also driven from the step ISR (tool actions): critical
        /// section mutex
        pub type ProbeMutexType = hwa::SyncCsMutexType;
        pub type ProbePwmMutexStrategy = hwa::SyncStandardStrategy<ProbeMutexType, super::device::PwmServo>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed"))] {
        pub type HotEndHotBedAdcMutexType = hwa::AsyncCsMutexType;
        pub type HotEndHotBedAdcMutexStrategy = hwa::AsyncStandardStrategy<HotEndHotBedAdcMutexType, super::device::HotEndHotBedAdc>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-fan-layer", feature = "with-fan-extra-1", feature = "with-coolant"))] {
        /// A single PWM bank (the slices of the heaters and the fans): the fans are also switched
        /// from the step ISR (tool actions), so a critical section mutex
        pub type PowerPwmMutexType = hwa::SyncCsMutexType;
        pub type PowerPwmMutexStrategy = hwa::SyncStandardStrategy<PowerPwmMutexType, super::device::PwmPower>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-fan-layer")] {
        pub type FanLayerPwmMutexStrategy = PowerPwmMutexStrategy;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-fan-extra-1")] {
        pub type FanExtra1PwmMutexStrategy = PowerPwmMutexStrategy;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-coolant")] {
        pub type CoolantPwmMutexStrategy = PowerPwmMutexStrategy;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature="with-hot-end")] {
        pub type HotEndAdcMutexStrategy = HotEndHotBedAdcMutexStrategy;
        pub type HotEndPwmMutexStrategy = PowerPwmMutexStrategy;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature="with-hot-bed")] {
        pub type HotBedAdcMutexStrategy = HotEndHotBedAdcMutexStrategy;
        pub type HotBedPwmMutexStrategy = PowerPwmMutexStrategy;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-print-job")] {
        pub type PrinterControllerSignalMutexType = AsyncSharedMutexType;
    }
}

//#endregion
