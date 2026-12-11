//! This module contains the peripheral and devices export required for ALL HWI boards
use crate::hwa;
#[allow(unused)]
use crate::processing;
#[allow(unused)]
use crate::tasks;
use hwa::HwiContract;

cfg_if::cfg_if! {
    if #[cfg(feature = "with-motion-core")] {
        /// The lock of the firmware controllers (probe, heaters, fans...): shared by both cores
        /// with `with-motion-core` (the motion commands run on the motion core), so a critical
        /// section mutex
        #[allow(unused)]
        pub type ControllerMutexType = hwa::AsyncCsMutexType;
    }
    else {
        /// The lock of the firmware controllers (probe, heaters, fans...): a single executor
        #[allow(unused)]
        pub type ControllerMutexType = hwa::AsyncNoopMutexType;
    }
}

//#region "The core and mandatory devices/peripherals"

pub type EventBus = hwa::GenericEventBus<
    <hwa::Contract as HwiContract>::EventBusMutexStrategy,
    <hwa::Contract as HwiContract>::EventBusPubSubMutexType,
>;

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-motion", feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))] {
        pub type DeferChannel = hwa::GenericDeferChannel<
            <hwa::Contract as HwiContract>::DeferChannelMutexType
        >;
    }
}

cfg_if::cfg_if! {
    if #[cfg(all(feature = "with-motion", feature = "with-motion-broadcast"))] {
        pub type MotionBroadcastChannel = hwa::GenericMotionBroadcastChannel<
            <hwa::Contract as HwiContract>::MotionBroadcastChannelMutexType
        >;

        pub type MotionSender = hwa::StaticAsyncController<
            <hwa::Contract as HwiContract>::MotionSenderMutexStrategy
        >;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-trinamic")] {
        pub type TrinamicUart = <hwa::Contract as HwiContract>::TrinamicUartDevice;
    }
}

pub type WatchDogController =
    hwa::StaticAsyncController<<hwa::Contract as HwiContract>::WatchDogMutexStrategy>;

cfg_if::cfg_if! {
    if #[cfg(feature = "with-motion")] {

        pub type StepActuatorMutexStrategy = <hwa::Contract as HwiContract>::StepActuatorMutexStrategy;
        pub type HwaStepActuator = hwa::StaticSyncController<StepActuatorMutexStrategy>;

        pub type MotionSignalMutexType = <hwa::Contract as HwiContract>::MotionSignalMutexType;

        pub type MotionRingBufferMutexStrategy = hwa::AsyncStandardStrategy<
            <hwa::Contract as HwiContract>::MotionRingBufferMutexType,
            hwa::controllers::motion_control::RingBuffer
        >;

        pub type MotionRingBuffer = hwa::StaticAsyncController<MotionRingBufferMutexStrategy>;

        pub type MotionConfigMutexStrategy = hwa::SyncStandardStrategy<
            <hwa::Contract as HwiContract>::MotionConfigMutexType,
            hwa::controllers::MotionConfigContent
        >;

        pub type MotionConfig = hwa::StaticSyncController<MotionConfigMutexStrategy>;

        pub type MotionStatusMutexStrategy = hwa::SyncStandardStrategy<
            <hwa::Contract as HwiContract>::MotionStatusMutexType,
            hwa::controllers::MotionStatusContent
        >;
        pub type MotionStatus = hwa::StaticSyncController<MotionStatusMutexStrategy>;

        pub type MotionDriverMutexStrategy = hwa::AsyncStandardStrategy<
            <hwa::Contract as HwiContract>::MotionDriverMutexType,
            hwa::drivers::MotionDriver
        >;

        pub type MotionDriver = hwa::StaticAsyncController<MotionDriverMutexStrategy>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-usb")] {
        pub type SerialUsbInputStream = <hwa::Contract as HwiContract>::SerialUsbRx;
        pub type SerialUsbTxController = hwa::StaticAsyncController<<hwa::Contract as HwiContract>::SerialUsbTx>;
    }
}
cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-port-1")] {
        pub type SerialPort1TxController = hwa::StaticAsyncController<<hwa::Contract as HwiContract>::SerialPort1Tx>;
        pub type SerialPort1InputStream = <hwa::Contract as HwiContract>::SerialPort1Rx;
    }
}
cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-port-2")] {
        pub type SerialPort2TxController = hwa::StaticAsyncController<<hwa::Contract as HwiContract>::SerialPort2Tx>;
        pub type SerialPort2InputStream = <hwa::Contract as HwiContract>::SerialPort2Rx;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-i2c")] {
        pub type I2CMotionMutexStrategy = <hwa::Contract as HwiContract>::I2cMotionMutexStrategy;
        pub type I2CMotionController = hwa::StaticSyncController<I2CMotionMutexStrategy>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-eeprom")] {
        pub type EepromController = hwa::StaticAsyncController<
            <hwa::Contract as HwiContract>::EepromMutexStrategy
        >;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-ps-on")] {
        pub type PSOnController = hwa::StaticSyncController<
            <hwa::Contract as HwiContract>::PSOnMutexStrategy
        >;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-probe")] {
        // A nested controller
        pub type InnerProbeController = hwa::controllers::GenericServoController<
            <hwa::Contract as HwiContract>::ProbePwm
        >;

        pub type ProbeControllerMutexStrategy = hwa::AsyncStandardStrategy<
                ControllerMutexType,
                InnerProbeController,
            >;

        pub type ProbeController = hwa::StaticAsyncController<
            ProbeControllerMutexStrategy
        >;

    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-hot-end")] {

        pub type HotEndPwmController = hwa::controllers::GenericPwmController<
            <hwa::Contract as HwiContract>::HotEndPwm
        >;
        pub type HotEndAdcController = hwa::controllers::GenericAdcController<
            <hwa::Contract as HwiContract>::HotEndAdc,
        >;

        pub type HotEndControllerMutexStrategy = hwa::AsyncStandardStrategy<
            ControllerMutexType,
            hwa::controllers::HeaterController<
                <hwa::Contract as HwiContract>::HotEndAdc,
                <hwa::Contract as HwiContract>::HotEndPwm,
            >
        >;
        pub type HotEndController = hwa::StaticAsyncController<HotEndControllerMutexStrategy>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(all(feature = "with-hot-end", multi_extruder))] {
        /// The hot-ends of the extruders past the first (`NUM_EXTRUDERS` > 1)
        pub type ExtraHotEndPwmController = hwa::controllers::GenericPwmController<
            <hwa::Contract as HwiContract>::ExtraHotEndPwm
        >;
        pub type ExtraHotEndAdcController = hwa::controllers::GenericAdcController<
            <hwa::Contract as HwiContract>::ExtraHotEndAdc,
        >;
        pub type ExtraHotEndHeater = hwa::controllers::HeaterController<
            <hwa::Contract as HwiContract>::ExtraHotEndAdc,
            <hwa::Contract as HwiContract>::ExtraHotEndPwm,
        >;
        pub type ExtraHotEndControllerMutexStrategy = hwa::AsyncStandardStrategy<ControllerMutexType, ExtraHotEndHeater>;
        pub type ExtraHotEndController = hwa::StaticAsyncController<ExtraHotEndControllerMutexStrategy>;
        /// One per extruder past the first
        pub type ExtraHotEndControllers = [ExtraHotEndController; hwa::NUM_EXTRUDERS - 1];
        /// Their mutexes (one static array)
        pub type ExtraHotEndMutexes = [hwa::AsyncMutex<ControllerMutexType, ExtraHotEndHeater>; hwa::NUM_EXTRUDERS - 1];
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-hot-bed")] {

        pub type HotBedPwmController = hwa::controllers::GenericPwmController<
            <hwa::Contract as HwiContract>::HotBedPwm
        >;
        pub type HotBedAdcController = hwa::controllers::GenericAdcController<
            <hwa::Contract as HwiContract>::HotBedAdc,
        >;

        pub type HotBedControllerMutexStrategy = hwa::AsyncStandardStrategy<
            ControllerMutexType,
            hwa::controllers::HeaterController<
                <hwa::Contract as HwiContract>::HotBedAdc,
                <hwa::Contract as HwiContract>::HotBedPwm,
            >
        >;
        pub type HotBedController = hwa::StaticAsyncController<HotBedControllerMutexStrategy>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-chamber")] {

        pub type ChamberPwmController = hwa::controllers::GenericPwmController<
            <hwa::Contract as HwiContract>::ChamberPwm
        >;
        pub type ChamberAdcController = hwa::controllers::GenericAdcController<
            <hwa::Contract as HwiContract>::ChamberAdc,
        >;

        pub type ChamberControllerMutexStrategy = hwa::AsyncStandardStrategy<
            ControllerMutexType,
            hwa::controllers::HeaterController<
                <hwa::Contract as HwiContract>::ChamberAdc,
                <hwa::Contract as HwiContract>::ChamberPwm,
            >
        >;
        pub type ChamberController = hwa::StaticAsyncController<ChamberControllerMutexStrategy>;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-fan-layer")] {
        // A nested controller
        pub type InnerFanLayerController = hwa::controllers::GenericPwmController<
            <hwa::Contract as HwiContract>::FanLayerPwm
        >;

        pub type FanLayerControllerMutexStrategy = hwa::AsyncStandardStrategy<
            ControllerMutexType,
            InnerFanLayerController,
        >;

        pub type FanLayerController = hwa::StaticAsyncController<
            FanLayerControllerMutexStrategy
        >;

    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-laser-or-spindle")] {

        // A nested controller
        pub type InnerLaserController = hwa::controllers::GenericPwmController<
            <hwa::Contract as HwiContract>::LaserPwm
        >;

        pub type LaserControllerMutexStrategy = hwa::AsyncStandardStrategy<
            ControllerMutexType,
            InnerLaserController,
        >;

        pub type LaserController = hwa::StaticAsyncController<
            LaserControllerMutexStrategy
        >;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-fan-extra-1")] {

        // A nested controller
        pub type InnerFanExtra1Controller = hwa::controllers::GenericPwmController<
            <hwa::Contract as HwiContract>::FanExtra1Pwm
        >;

        pub type FanExtra1ControllerMutexStrategy = hwa::AsyncStandardStrategy<
            ControllerMutexType,
            InnerFanExtra1Controller,
        >;

        pub type FanExtra1Controller = hwa::StaticAsyncController<
            FanExtra1ControllerMutexStrategy
        >;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-coolant")] {

        // A nested controller
        pub type InnerCoolantController = hwa::controllers::GenericPwmController<
            <hwa::Contract as HwiContract>::CoolantPwm
        >;

        pub type CoolantControllerMutexStrategy = hwa::AsyncStandardStrategy<
            ControllerMutexType,
            InnerCoolantController,
        >;

        pub type CoolantController = hwa::StaticAsyncController<
            CoolantControllerMutexStrategy
        >;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-sd-card")] {
        // A nested controller

        pub type SDCardInnerController = hwa::controllers::GenericSDCardController<
            <hwa::Contract as HwiContract>::SDCardBlockDevice,
            {<hwa::Contract as HwiContract>::SD_CARD_MAX_DIRS},
            {<hwa::Contract as HwiContract>::SD_CARD_MAX_FILES},
            {<hwa::Contract as HwiContract>::SD_CARD_MAX_DIRS + <hwa::Contract as HwiContract>::SD_CARD_MAX_FILES},
        >;

        pub type SDCardControllerMutexStrategy = hwa::AsyncStandardStrategy<
            ControllerMutexType,
            SDCardInnerController,
        >;

        pub type SDCardController = hwa::controllers::GenericSDCardController<
            <hwa::Contract as HwiContract>::SDCardBlockDevice,
            {<hwa::Contract as HwiContract>::SD_CARD_MAX_DIRS},
            {<hwa::Contract as HwiContract>::SD_CARD_MAX_FILES},
            {<hwa::Contract as HwiContract>::SD_CARD_MAX_DIRS + <hwa::Contract as HwiContract>::SD_CARD_MAX_FILES},
        >;

        /// The entries opened for a path (parent directories, then the file or directory)
        pub type SDCardPath = heapless::Vec<
            hwa::sd_card::EntryRef,
            {<hwa::Contract as HwiContract>::SD_CARD_MAX_DIRS + <hwa::Contract as HwiContract>::SD_CARD_MAX_FILES},
        >;

    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-print-job")] {
        // A nested controller

        pub type PrinterControllerSignalMutexType = <hwa::Contract as HwiContract>::PrinterControllerSignalMutexType;

        /// The stream of the print job file
        pub type PrintJobStream = hwa::controllers::sd_card_controller::SDCardStream<
            <hwa::Contract as HwiContract>::SDCardBlockDevice,
            {<hwa::Contract as HwiContract>::SD_CARD_MAX_DIRS},
            {<hwa::Contract as HwiContract>::SD_CARD_MAX_FILES},
            {<hwa::Contract as HwiContract>::SD_CARD_MAX_DIRS + <hwa::Contract as HwiContract>::SD_CARD_MAX_FILES}
        >;

        /// The parser of the print job: on [processing::GCodeInputStream::PrintJob], the stream type
        /// of the host channels too, so that the G-code parser is instantiated once
        pub type SDCardLineParser = processing::GCodeLineParser<processing::GCodeInputStream>;
    }
}
