//! Main program (entry point)
#![allow(stable_features)]
#![cfg_attr(not(feature = "native"), no_std)]
#![cfg_attr(not(feature = "native"), no_main)]
#![doc = include_str!("../../design/architecture.md")]

// More than one extruder (`NUM_EXTRUDERS`): the E motors and hot-ends of the board
#[cfg(all(multi_extruder, not(feature = "with-e-axis")))]
compile_error!("NUM_EXTRUDERS: more than one extruder needs the E axis (`with-e-axis`)");
#[cfg(feature = "with-e-axis")]
const _: () = assert!(
    hwa::NUM_EXTRUDERS <= <hwa::Contract as hwa::HwiContract>::MAX_EXTRUDERS,
    "NUM_EXTRUDERS: more extruders than the board drives (the native simulator 4, the MKS Robin Nano V3.1 2, the others 1)"
);

// The chamber needs a spare heater output and thermistor, mapped by the board
#[cfg(all(feature = "with-chamber", not(any(feature = "native", feature = "mks_robin_nano"))))]
compile_error!("with-chamber: this board has no chamber heater and thermistor mapped (the native simulator and the MKS Robin Nano V3.1 have them)");

extern crate alloc;
extern crate core;
pub mod helpers;
pub mod hwa;
#[cfg(feature = "with-motion")]
pub mod motion;
pub mod processing;
pub mod tasks;

#[allow(unused)]
use hwa::{Contract, HwiContract, RawHwiResource};

use hwa::math;
#[allow(unused)]
use math::{Real, TVector};

//noinspection RsUnresolvedReference
///! Program entry point
#[embassy_executor::main]
async fn main(spawner: embassy_executor::Spawner) {
    printhor_main(spawner, true).await;
}

pub async fn printhor_main(spawner: embassy_executor::Spawner, keep_feeding: bool) {
    hwa::Contract::init_logger();
    hwa::info!("Log ready. Starting...");

    hwa::Contract::init_heap();
    hwa::info!(
        "Initializing {} {}",
        hwa::Contract::FIRMWARE_NAME,
        hwa::Contract::FIRMWARE_VERSION
    );

    let wdt = sys_start(spawner).await;

    // The core of the main function is just to periodically feed watchdog: a wake-up every two
    // seconds, the executor asleep meanwhile. Also after an unrecoverable failure of the start-up
    // (see [sys_start]), where the firmware stays halted, refusing every command: a reset by the
    // watchdog would only repeat the failure (and lose its alert)
    if keep_feeding {
        let mut ticker = embassy_time::Ticker::every(embassy_time::Duration::from_secs(2));
        loop {
            {
                wdt.lock().await.pet();
            }
            ticker.next().await;
        }
    }
}

/// Sets up the board and the machine and spawns its tasks. Never fails: what cannot be set up is
/// an unrecoverable failure of the start-up (see [hwa::raise_init_failure]), which the rest of the
/// start-up goes on without. At its end, such a failure is published
/// ([hwa::EventFlags::SYS_BOOT_FAILURE]) and shown on the display (`M117`), and the control task
/// refuses every command
async fn sys_start(spawner: embassy_executor::Spawner) -> hwa::types::WatchDogController {
    //#region "Init contract"

    let context = hwa::Contract::init(spawner).await;

    hwa::info!(
        "HWI setup completed. Allocated {} bytes for context.",
        core::mem::size_of_val(&context)
    );
    hwa::info!(
        "Vector<Real> size: {} bytes",
        core::mem::size_of::<TVector<Real>>()
    );

    //#endregion

    //#region "Setup event bus"

    type EventBusMutexStrategyType = <hwa::Contract as HwiContract>::EventBusMutexStrategy;
    type EventBusPubSubMutexType = <hwa::Contract as HwiContract>::EventBusPubSubMutexType;

    let event_bus: hwa::GenericEventBus<EventBusMutexStrategyType, EventBusPubSubMutexType> =
        hwa::GenericEventBus::new(hwa::make_static_async_controller!(
            "EventBus",
            EventBusMutexStrategyType,
            hwa::EventBusChannelController::new(hwa::make_static_ref!(
                "EventBusChannel",
                hwa::EventBusPubSubType<EventBusPubSubMutexType>,
                hwa::EventBusPubSubType::new(),
            )),
        ));

    event_bus
        .publish_event(hwa::EventStatus::containing(hwa::EventFlags::SYS_BOOTING))
        .await;

    //#endregion

    //#region "Setup defer channel (if hotends or motion are enabled)"

    cfg_if::cfg_if! {
        if #[cfg(any(feature = "with-motion", feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))] {
            type DeferChannelMutexType = <hwa::Contract as HwiContract>::DeferChannelMutexType;
            let _defer_channel: hwa::GenericDeferChannel<DeferChannelMutexType> = {
                hwa::GenericDeferChannel::new(hwa::make_static_ref!(
                    "DeferChannel",
                    hwa::DeferChannelChannelType<DeferChannelMutexType>,
                    hwa::DeferChannelChannelType::new()
                ))
            };
        }
    }

    //#endregion

    //#region "Setup motion broadcast channel (if with-motion-broadcast is enabled)"

    cfg_if::cfg_if! {
        if #[cfg(all(feature = "with-motion", feature = "with-motion-broadcast"))] {
            type MotionBroadcastChannelMutexType = <hwa::Contract as HwiContract>::MotionBroadcastChannelMutexType;
            let _motion_broadcast_channel: hwa::GenericMotionBroadcastChannel<MotionBroadcastChannelMutexType> = {
                hwa::GenericMotionBroadcastChannel::new(hwa::make_static_ref!(
                    "MotionBroadcastChannel",
                    hwa::MotionBroadcastChannelType<MotionBroadcastChannelMutexType>,
                    hwa::MotionBroadcastChannelType::new()
                ))
            };
        }
    }

    //#endregion

    //#region "Setup System WatchDog"

    let sys_watch_dog = context.sys_watch_dog.clone();
    sys_watch_dog.lock().await.unleash();

    //#endregion

    //#region "Init controllers and spawn Tasks"
    cfg_if::cfg_if! {
        if #[cfg(any(feature="with-motion-stepper", feature="with-motion-broadcast"))] {
            Contract::setup_ticker()
        }
    }
    //#endregion

    //#region "Init controllers and spawn Tasks"

    let processor = init_controllers_and_spawn_tasks(
        spawner,
        event_bus.clone(),
        #[cfg(any(
            feature = "with-motion",
            feature = "with-hot-end",
            feature = "with-hot-bed"
        ))]
        _defer_channel,
        #[cfg(all(feature = "with-motion", feature = "with-motion-broadcast"))]
        _motion_broadcast_channel,
        context,
        sys_watch_dog.clone(),
    )
    .await;

    event_bus
        .publish_event(hwa::EventStatus::not_containing(hwa::EventFlags::SYS_BOOTING))
        .await;

    // The stepper task started (it empties the queue of moves). An alarm raised meanwhile (e.g. a
    // heater fault at startup) does not stop the boot: the system starts in alarm mode,
    // recoverable with M999. Not waited for after a failure (the stepper may be the task that
    // could not be spawned), and bounded: a stepper that never starts is a failure too
    #[cfg(feature = "with-motion")]
    if !hwa::init_failed() {
        let started = helpers::wait_for_flags(&event_bus, hwa::EventFlags::MOV_QUEUE_EMPTY, true);
        if embassy_time::with_timeout(embassy_time::Duration::from_secs(10), started).await.is_err() {
            hwa::raise_init_failure("motion (the stepper did not start)");
        }
    }

    match hwa::init_failure() {
        None => hwa::info!(
            "Tasks spawned. Allocated {} bytes for shared state. Firing SYS_READY.",
            hwa::Contract::stack_reservation_current_size(),
        ),
        // Before SYS_READY, which the control task waits for: it refuses every command from the
        // first one. The other tasks run (e.g. the thermal protection), idle
        Some(what) => report_init_failure(&event_bus, &processor, what).await,
    }
    event_bus
        .publish_event(hwa::EventStatus::containing(hwa::EventFlags::SYS_READY))
        .await;
    sys_watch_dog

    //#endregion
}

/// Reports an unrecoverable failure of the start-up (`what` failed, see [hwa::raise_init_failure]):
/// published on the event bus ([hwa::EventFlags::SYS_BOOT_FAILURE], never cleared) and shown on the
/// display (`M117`). The commands are refused by the control task, but the reset (`M79`)
pub(crate) async fn report_init_failure(
    event_bus: &hwa::types::EventBus,
    processor: &processing::GCodeProcessor,
    what: &str,
) {
    event_bus
        .publish_event(hwa::EventStatus::containing(hwa::EventFlags::SYS_BOOT_FAILURE))
        .await;
    hwa::error!("Unable to start ({} failed): halted, every command is refused", what);
    // Bounded: the display may be on the port that failed (e.g. the USB, its task not spawned),
    // whose writes would wait forever
    let alert = ["Init failed: ", what, ". Halted"];
    let _ = embassy_time::with_timeout(embassy_time::Duration::from_secs(1), processor.display_message(&alert)).await;
}

/// Spawns a task of the start-up. One that cannot be spawned is an unrecoverable failure of the
/// start-up (see [hwa::raise_init_failure]): the others are spawned all the same (the control task
/// too, which then answers every command with that error)
fn spawn_task<S>(
    spawner: embassy_executor::Spawner,
    what: &'static str,
    task: Result<embassy_executor::SpawnToken<S>, embassy_executor::SpawnError>,
) {
    match task {
        Ok(token) => spawner.spawn(token),
        Err(_) => hwa::raise_init_failure(what),
    }
}

async fn init_controllers_and_spawn_tasks(
    spawner: embassy_executor::Spawner,
    event_bus: hwa::types::EventBus,
    #[cfg(any(
        feature = "with-motion",
        feature = "with-hot-end",
        feature = "with-hot-bed"
    ))]
    _defer_channel: hwa::types::DeferChannel,
    #[cfg(all(feature = "with-motion", feature = "with-motion-broadcast"))]
    _motion_broadcast_channel: hwa::types::MotionBroadcastChannel,
    _context: hwa::HwiContext<hwa::Contract>,
    _wd: hwa::types::WatchDogController,
) -> processing::GCodeProcessor {
    //#region "Init printer controller (if with-print-job is set)"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-print-job")] {
            let printer_controller = hwa::controllers::PrinterController::new(event_bus.clone());
        }
    }

    //#endregion

    //#region "Init Probe controller (if with-probe is set)"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-probe")] {

            let probe_controller = hwa::make_static_async_controller!(
                "ProbeController",
                hwa::types::ProbeControllerMutexStrategy,
                hwa::types::InnerProbeController::new(
                    _context.probe_pwm,
                    _context.probe_pwm_channel.take(),
                )
            );
            // As Marlin does at start-up: without a servo signal the BLTouch stays in whatever
            // state it powered up (or an alarm), so release any alarm and stow the pin
            {
                use hwa::controllers::ProbeTrait;
                probe_controller
                    .lock()
                    .await
                    .probe_pin_up(hwa::controllers::PROBE_SETTLE_US)
                    .await;
            }
        }
    }

    //#endregion

    //#region "Init HotEnd controller (if with-hot-end is set)"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-hot-end")] {
            let hot_end_controller: hwa::types::HotEndController = hwa::make_static_async_controller!(
                "HotEndController",
                hwa::types::HotEndControllerMutexStrategy,
                hwa::controllers::HeaterController::new(
                    hwa::types::HotEndAdcController::new(
                        _context.hot_end_adc,
                        _context.hot_end_adc_pin.take(),
                        <hwa::Contract as HwiContract>::HOT_END_ADC_V_REF_DEFAULT_SAMPLE,
                    ),
                    hwa::types::HotEndPwmController::new(
                        _context.hot_end_pwm,
                        _context.hot_end_pwm_channel.take(),
                    ),
                    <hwa::Contract as HwiContract>::HOT_END_THERM_BETA,
                    <hwa::Contract as HwiContract>::HOT_END_THERM_NOMINAL_RESISTANCE,
                    <hwa::Contract as HwiContract>::HOT_END_THERM_PULL_UP_RESISTANCE,
                    _defer_channel.clone(),
                    hwa::DeferAction::HotEndTemperature,
                    hwa::EventFlags::HOT_END_TEMP_OK,
                    hwa::controllers::HeaterConfig {
                        max_temp: <hwa::Contract as HwiContract>::HOT_END_MAX_TEMP,
                        min_temp: <hwa::Contract as HwiContract>::HOT_END_MIN_TEMP,
                        protection_hysteresis: <hwa::Contract as HwiContract>::HOT_END_THERMAL_PROTECTION_HYSTERESIS,
                        protection_period_s: <hwa::Contract as HwiContract>::HOT_END_THERMAL_PROTECTION_PERIOD_S,
                        watch_increase: <hwa::Contract as HwiContract>::HOT_END_WATCH_TEMP_INCREASE,
                        watch_period_s: <hwa::Contract as HwiContract>::HOT_END_WATCH_TEMP_PERIOD_S,
                        temp_window: <hwa::Contract as HwiContract>::HOT_END_TEMP_WINDOW,
                        pid: (
                            <hwa::Contract as HwiContract>::HOT_END_PID_KP,
                            <hwa::Contract as HwiContract>::HOT_END_PID_KI,
                            <hwa::Contract as HwiContract>::HOT_END_PID_KD,
                        ),
                    },
                )
            );
            hot_end_controller.lock().await
                .init(<hwa::Contract as HwiContract>::HOT_END_ADC_V_REF_DEFAULT_MV).await;
        }
    }

    // The hot-ends of the other extruders (`NUM_EXTRUDERS` > 1): as the first one, the thermistor
    // of each on the ADC pin and its heater on the PWM channel the board gives
    cfg_if::cfg_if! {
        if #[cfg(all(feature = "with-hot-end", multi_extruder))] {
            type C = hwa::Contract;
            let mut extruder: usize = 0;
            let heaters = _context.extra_hot_end_pins.map(|(adc_pin, pwm_channel)| {
                extruder += 1;
                // The thermistor (beta, nominal resistance, pull-up) and the PID of T1 to T3; those
                // of the first hot-end past them
                let (beta, r25, pull_up, pid) = match extruder {
                    1 => (
                        <C as HwiContract>::HOT_END_1_THERM_BETA,
                        <C as HwiContract>::HOT_END_1_THERM_NOMINAL_RESISTANCE,
                        <C as HwiContract>::HOT_END_1_THERM_PULL_UP_RESISTANCE,
                        (<C as HwiContract>::HOT_END_1_PID_KP, <C as HwiContract>::HOT_END_1_PID_KI, <C as HwiContract>::HOT_END_1_PID_KD),
                    ),
                    2 => (
                        <C as HwiContract>::HOT_END_2_THERM_BETA,
                        <C as HwiContract>::HOT_END_2_THERM_NOMINAL_RESISTANCE,
                        <C as HwiContract>::HOT_END_2_THERM_PULL_UP_RESISTANCE,
                        (<C as HwiContract>::HOT_END_2_PID_KP, <C as HwiContract>::HOT_END_2_PID_KI, <C as HwiContract>::HOT_END_2_PID_KD),
                    ),
                    3 => (
                        <C as HwiContract>::HOT_END_3_THERM_BETA,
                        <C as HwiContract>::HOT_END_3_THERM_NOMINAL_RESISTANCE,
                        <C as HwiContract>::HOT_END_3_THERM_PULL_UP_RESISTANCE,
                        (<C as HwiContract>::HOT_END_3_PID_KP, <C as HwiContract>::HOT_END_3_PID_KI, <C as HwiContract>::HOT_END_3_PID_KD),
                    ),
                    _ => (
                        <C as HwiContract>::HOT_END_THERM_BETA,
                        <C as HwiContract>::HOT_END_THERM_NOMINAL_RESISTANCE,
                        <C as HwiContract>::HOT_END_THERM_PULL_UP_RESISTANCE,
                        (<C as HwiContract>::HOT_END_PID_KP, <C as HwiContract>::HOT_END_PID_KI, <C as HwiContract>::HOT_END_PID_KD),
                    ),
                };
                hwa::AsyncMutex::<hwa::types::ControllerMutexType, hwa::types::ExtraHotEndHeater>::new(
                    hwa::controllers::HeaterController::new(
                        hwa::types::ExtraHotEndAdcController::new(
                            _context.extra_hot_end_adc.clone(),
                            adc_pin.take(),
                            <C as HwiContract>::HOT_END_ADC_V_REF_DEFAULT_SAMPLE,
                        ),
                        hwa::types::ExtraHotEndPwmController::new(_context.extra_hot_end_pwm.clone(), pwm_channel.take()),
                        beta,
                        r25,
                        pull_up,
                        _defer_channel.clone(),
                        hwa::DeferAction::ExtraHotEndTemperature(extruder as u8),
                        hwa::EventFlags::hot_end_temp_ok(extruder),
                        hwa::controllers::HeaterConfig {
                            max_temp: <C as HwiContract>::HOT_END_MAX_TEMP,
                            min_temp: <C as HwiContract>::HOT_END_MIN_TEMP,
                            protection_hysteresis: <C as HwiContract>::HOT_END_THERMAL_PROTECTION_HYSTERESIS,
                            protection_period_s: <C as HwiContract>::HOT_END_THERMAL_PROTECTION_PERIOD_S,
                            watch_increase: <C as HwiContract>::HOT_END_WATCH_TEMP_INCREASE,
                            watch_period_s: <C as HwiContract>::HOT_END_WATCH_TEMP_PERIOD_S,
                            temp_window: <C as HwiContract>::HOT_END_TEMP_WINDOW,
                            pid,
                        },
                    ),
                )
            });
            let heaters: &'static hwa::types::ExtraHotEndMutexes =
                hwa::make_static_ref!("ExtraHotEndControllers", hwa::types::ExtraHotEndMutexes, heaters);
            let extra_hot_end_controllers: hwa::types::ExtraHotEndControllers = heaters
                .each_ref()
                .map(|h| hwa::StaticAsyncController::new(hwa::types::ExtraHotEndControllerMutexStrategy::new(h)));
            for h in extra_hot_end_controllers.iter() {
                h.lock().await.init(<C as HwiContract>::HOT_END_ADC_V_REF_DEFAULT_MV).await;
            }
        }
    }

    //#endregion

    //#region "Init HotBed controller (if with-hot-bed is set)"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-hot-bed")] {
            let hot_bed_controller: hwa::types::HotBedController = hwa::make_static_async_controller!(
                "HotBedController",
                hwa::types::HotBedControllerMutexStrategy,
                hwa::controllers::HeaterController::new(
                    hwa::types::HotBedAdcController::new(
                        _context.hot_bed_adc,
                        _context.hot_bed_adc_pin.take(),
                        <hwa::Contract as HwiContract>::HOT_BED_ADC_V_REF_DEFAULT_SAMPLE,
                    ),
                    hwa::types::HotBedPwmController::new(
                        _context.hot_bed_pwm,
                        _context.hot_bed_pwm_channel.take(),
                    ),
                    <hwa::Contract as HwiContract>::HOT_BED_THERM_BETA,
                    <hwa::Contract as HwiContract>::HOT_BED_THERM_NOMINAL_RESISTANCE,
                    <hwa::Contract as HwiContract>::HOT_BED_THERM_PULL_UP_RESISTANCE,
                    _defer_channel.clone(),
                    hwa::DeferAction::HotBedTemperature,
                    hwa::EventFlags::HOT_BED_TEMP_OK,
                    hwa::controllers::HeaterConfig {
                        max_temp: <hwa::Contract as HwiContract>::HOT_BED_MAX_TEMP,
                        min_temp: <hwa::Contract as HwiContract>::HOT_BED_MIN_TEMP,
                        protection_hysteresis: <hwa::Contract as HwiContract>::HOT_BED_THERMAL_PROTECTION_HYSTERESIS,
                        protection_period_s: <hwa::Contract as HwiContract>::HOT_BED_THERMAL_PROTECTION_PERIOD_S,
                        watch_increase: <hwa::Contract as HwiContract>::HOT_BED_WATCH_TEMP_INCREASE,
                        watch_period_s: <hwa::Contract as HwiContract>::HOT_BED_WATCH_TEMP_PERIOD_S,
                        temp_window: <hwa::Contract as HwiContract>::HOT_BED_TEMP_WINDOW,
                        pid: (
                            <hwa::Contract as HwiContract>::HOT_BED_PID_KP,
                            <hwa::Contract as HwiContract>::HOT_BED_PID_KI,
                            <hwa::Contract as HwiContract>::HOT_BED_PID_KD,
                        ),
                    },
                )
            );
            hot_bed_controller.lock().await
                .init(<hwa::Contract as HwiContract>::HOT_BED_ADC_V_REF_DEFAULT_MV).await;
        }
    }

    //#endregion

    //#region "Init Chamber controller (if with-chamber is set)"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-chamber")] {
            let chamber_controller: hwa::types::ChamberController = hwa::make_static_async_controller!(
                "ChamberController",
                hwa::types::ChamberControllerMutexStrategy,
                hwa::controllers::HeaterController::new(
                    hwa::types::ChamberAdcController::new(
                        _context.chamber_adc,
                        _context.chamber_adc_pin.take(),
                        <hwa::Contract as HwiContract>::CHAMBER_ADC_V_REF_DEFAULT_SAMPLE,
                    ),
                    hwa::types::ChamberPwmController::new(
                        _context.chamber_pwm,
                        _context.chamber_pwm_channel.take(),
                    ),
                    <hwa::Contract as HwiContract>::CHAMBER_THERM_BETA,
                    <hwa::Contract as HwiContract>::CHAMBER_THERM_NOMINAL_RESISTANCE,
                    <hwa::Contract as HwiContract>::CHAMBER_THERM_PULL_UP_RESISTANCE,
                    _defer_channel.clone(),
                    hwa::DeferAction::ChamberTemperature,
                    hwa::EventFlags::CHAMBER_TEMP_OK,
                    hwa::controllers::HeaterConfig {
                        max_temp: <hwa::Contract as HwiContract>::CHAMBER_MAX_TEMP,
                        min_temp: <hwa::Contract as HwiContract>::CHAMBER_MIN_TEMP,
                        protection_hysteresis: <hwa::Contract as HwiContract>::CHAMBER_THERMAL_PROTECTION_HYSTERESIS,
                        protection_period_s: <hwa::Contract as HwiContract>::CHAMBER_THERMAL_PROTECTION_PERIOD_S,
                        watch_increase: <hwa::Contract as HwiContract>::CHAMBER_WATCH_TEMP_INCREASE,
                        watch_period_s: <hwa::Contract as HwiContract>::CHAMBER_WATCH_TEMP_PERIOD_S,
                        temp_window: <hwa::Contract as HwiContract>::CHAMBER_TEMP_WINDOW,
                        pid: (
                            <hwa::Contract as HwiContract>::CHAMBER_PID_KP,
                            <hwa::Contract as HwiContract>::CHAMBER_PID_KI,
                            <hwa::Contract as HwiContract>::CHAMBER_PID_KD,
                        ),
                    },
                )
            );
            chamber_controller.lock().await
                .init(<hwa::Contract as HwiContract>::CHAMBER_ADC_V_REF_DEFAULT_MV).await;
        }
    }

    //#endregion

    //#region "Init Laser controller (if with-laser-or-spindle is set)"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-laser-or-spindle")] {

            let laser_controller = hwa::make_static_async_controller!(
                "LaserController",
                hwa::types::LaserControllerMutexStrategy,
                hwa::types::InnerLaserController::new(
                    _context.laser_pwm,
                    _context.laser_pwm_channel.take(),
                )
            );
        }
    }

    //#endregion

    //#region "Init FanLayer controller (if with-fan-layer is set)"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-fan-layer")] {

            let fan_layer_controller = hwa::make_static_async_controller!(
                "FanLayerController",
                hwa::types::FanLayerControllerMutexStrategy,
                hwa::types::InnerFanLayerController::new(
                    _context.fan_layer_pwm,
                    _context.fan_layer_pwm_channel.take(),
                )
            );
        }
    }

    //#endregion

    //#region "Init Coolant controller (if with-coolant is set)"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-coolant")] {

            let coolant_controller = hwa::make_static_async_controller!(
                "CoolantController",
                hwa::types::CoolantControllerMutexStrategy,
                hwa::types::InnerCoolantController::new(
                    _context.coolant_pwm,
                    _context.coolant_pwm_channel.take(),
                )
            );
        }
    }

    //#endregion

    //#region "Init FanExtra controller (if with-fan-extra-1 is set)"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-fan-extra-1")] {

            let fan_extra1_controller = hwa::make_static_async_controller!(
                "FanExtra1Controller",
                hwa::types::FanExtra1ControllerMutexStrategy,
                hwa::types::InnerFanExtra1Controller::new(
                    _context.fan_extra1_pwm,
                    _context.fan_extra1_pwm_channel.take(),
                )
            );
        }
    }

    //#endregion

    //#region "Init SD-Card controller (if with-sd-card is set)"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-sd-card")] {

            type SDManager = hwa::AsyncStandardStrategy<
                    hwa::AsyncNoopMutexType,
                    hwa::sd_card::SDStateManager<
                        <hwa::Contract as HwiContract>::SDCardBlockDevice,
                        {<hwa::Contract as HwiContract>::SD_CARD_MAX_DIRS},
                        {<hwa::Contract as HwiContract>::SD_CARD_MAX_FILES},
                        {<hwa::Contract as HwiContract>::SD_CARD_MAX_DIRS + <hwa::Contract as HwiContract>::SD_CARD_MAX_FILES},
                    >
                >;

            let card = hwa::sd_card::SDStateManager::new(
                _context.sd_card_block_device, 0
            ).await;

            let sd_card_controller = hwa::controllers::GenericSDCardController::new(
                hwa::make_static_async_controller!(
                    "SDCardManager",
                    SDManager,
                    card
                )
            ).await;
        }
    }

    //#endregion

    //#region "Init motion Controllers (if with-motion is set)"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            let step_actuator = hwa::controllers::StepActuatorController::new(
                hwa::make_static_sync_controller!(
                    "StepActuator",
                    hwa::types::StepActuatorMutexStrategy,
                    _context.motion_pins,
                ),
                #[cfg(feature = "with-motion-broadcast")]
                _motion_broadcast_channel.clone(),
            );

            step_actuator.disable_steppers(hwa::CoordSel::all_axis());
            step_actuator.set_forward_direction(hwa::CoordSel::all_axis(), hwa::CoordSel::all_axis());

            let motion_config = hwa::controllers::MotionConfig::new(hwa::make_static_sync_controller!(
                "MotionConfig",
                hwa::types::MotionConfigMutexStrategy,
                hwa::controllers::MotionConfigContent::new()
            ));
            #[cfg(feature = "with-trinamic")]
            let trinamic_controller = hwa::controllers::TrinamicController::new(
                _context.trinamic_uart, motion_config.clone()
            );
            let motion_status = hwa::controllers::MotionStatus::new(hwa::make_static_sync_controller!(
                "MotionStatus",
                hwa::types::MotionStatusMutexStrategy,
                hwa::controllers::MotionStatusContent::new()
            ));
            let motion_planner = {
                let motion_driver = hwa::make_static_async_controller!(
                    "MotionDriver",
                    hwa::types::MotionDriverMutexStrategy,
                    hwa::drivers::MotionDriver::new(
                        step_actuator.clone(),
                        #[cfg(feature = "with-trinamic")]
                        trinamic_controller,
                        #[cfg(feature = "with-probe")]
                        probe_controller.clone(),
                        #[cfg(feature = "with-fan-layer")]
                        fan_layer_controller.clone(),
                        #[cfg(feature = "with-fan-extra-1")]
                        fan_extra1_controller.clone(),
                        #[cfg(feature = "with-laser-or-spindle")]
                        laser_controller.clone(),
                        #[cfg(feature = "with-coolant")]
                        coolant_controller.clone(),
                    )
                );

                hwa::controllers::MotionPlanner::new(
                    _defer_channel.clone(),
                    motion_config.clone(),
                    motion_status.clone(),
                    motion_driver,
                    step_actuator,
                )
            };

        }
    }

    //#endregion

    //#region "Init Gcode processor"

    let processor: processing::GCodeProcessor = processing::GCodeProcessor::new(
        event_bus.clone(),
        #[cfg(feature = "with-serial-usb")]
        _context.serial_usb_tx,
        #[cfg(feature = "with-serial-port-1")]
        _context.serial_port_1_tx,
        #[cfg(feature = "with-serial-port-2")]
        _context.serial_port_2_tx,
        #[cfg(feature = "with-motion")]
        motion_planner,
        #[cfg(feature = "with-ps-on")]
        _context.ps_on,
        #[cfg(feature = "with-probe")]
        probe_controller,
        #[cfg(feature = "with-hot-end")]
        hot_end_controller.clone(),
        #[cfg(all(feature = "with-hot-end", multi_extruder))]
        extra_hot_end_controllers,
        #[cfg(feature = "with-hot-bed")]
        hot_bed_controller.clone(),
        #[cfg(feature = "with-chamber")]
        chamber_controller.clone(),
        #[cfg(feature = "with-fan-layer")]
        fan_layer_controller.clone(),
        #[cfg(feature = "with-fan-extra-1")]
        fan_extra1_controller.clone(),
        #[cfg(feature = "with-laser-or-spindle")]
        laser_controller,
        #[cfg(feature = "with-coolant")]
        coolant_controller,
        #[cfg(feature = "with-eeprom")]
        _context.eeprom,
    );

    //#endregion

    //#region "Power supply on at boot (with-ps-on and with-ps-on-default-on)"

    // Before the tasks: they start with the power on, as if an M80 had come first
    #[cfg(all(feature = "with-ps-on", feature = "with-ps-on-default-on"))]
    processor.power_on_at_boot().await;

    //#endregion

    //#region "Configure Motion defaults (if with-motion is set)"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {

            motion_config.apply_defaults();


            // Make homing unneeded. Only when explicitly requested for debugging: on a real machine
            // (and in the simulator, which behaves as one) the position is unknown until G28.
            #[cfg(feature = "debug-skip-homing")]
            {
                hwa::warn!("Virtually homing");
                let pos = hwa::controllers::Position::new_with_world_projection(
                    &Contract::DEFAULT_WORLD_ORIGIN_WU
                );
                motion_status.update_last_planned_position(0, &pos);
                motion_status.update_current_position(0, &pos);
            }
        }
    }

    //#endregion

    //#region "Retrieve the stored settings (if with-eeprom is set)"

    // After the defaults have been applied: the stored settings override them
    #[cfg(feature = "with-eeprom")]
    match processing::settings_store::retrieve(&processor).await {
        Ok((_size, _crc)) => {
            hwa::info!("Stored settings retrieved ({} bytes; crc {})", _size, _crc);
        }
        // A blank EEPROM (nothing ever stored, e.g. the first boot) is not an anomaly
        Err(processing::settings_store::SettingsError::Empty) => {
            hwa::info!("Using the default settings: No stored settings");
        }
        Err(_e) => {
            hwa::warn!("Using the default settings: {}", _e.description());
        }
    }

    //#endregion

    hwa::info!("HWA setup completed. Spawning tasks...");

    //#region "Spawn print-job task (if with-print-job is set)"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-print-job")] {
            spawn_task(spawner, "print job task", tasks::task_print_job::task_print_job(
                processor.clone(),
                printer_controller.clone(),
                sd_card_controller.clone(),
            ));
        }
    }

    //#endregion

    //#region "Spawn motion tasks (if with-motion and with-motion-broadcast are set)"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            #[cfg(not(feature = "with-motion-core"))]
            spawn_task(spawner, "stepper task", tasks::task_stepper::task_stepper(
                event_bus.clone(),
                processor.motion_planner.clone(),
                _wd,
            ));

            // The stepper task and the motion commands (planning) on the motion core, with the
            // step ticker: the rest stays on this core (see tasks::task_motion_core)
            #[cfg(feature = "with-motion-core")]
            {
                let stepper_event_bus = event_bus.clone();
                let stepper_motion_planner = processor.motion_planner.clone();
                let motion_processor = processor.clone();
                hwa::Contract::launch_motion_core(_context.motion_core, move |core_spawner| {
                    // Before the executor polls any task: before the stepper empties the queue
                    // (MOV_QUEUE_EMPTY, waited for by the start-up)
                    spawn_task(core_spawner, "stepper task (motion core)",
                        tasks::task_stepper::task_stepper(stepper_event_bus, stepper_motion_planner, _wd));
                    spawn_task(core_spawner, "motion commands task (motion core)",
                        tasks::task_motion_core::task_motion_core(motion_processor));
                });
            }

            cfg_if::cfg_if! {
                if #[cfg(feature = "with-motion-broadcast")] {
                    match tasks::task_motion_broadcast::task_motion_broadcast(
                        _motion_broadcast_channel,
                        motion_config,
                        _context.motion_sender
                    ) {
                        Ok(token) => {
                            if hwa::Contract::launch_high_priotity(_context.high_priority_core, token).is_err() {
                                hwa::raise_init_failure("motion broadcast (its core)");
                            }
                        }
                        Err(_) => hwa::raise_init_failure("motion broadcast task"),
                    }
                }
            }
        }
    }

    //#endregion

    //#region "Spawn the Trinamic drivers task (if with-motion and with-trinamic are set)"

    #[cfg(all(feature = "with-motion", feature = "with-trinamic"))]
    spawn_task(spawner, "Trinamic task", tasks::task_trinamic::task_trinamic(processor.clone()));

    //#endregion

    //#region "Spawn temperature task (if with-hot-end or with-hot-bed are set)"

    cfg_if::cfg_if! {
        if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))] {
            spawn_task(spawner, "temperature task", tasks::task_temperature::task_temperature(processor.clone()));
        }
    }

    //#endregion

    //#region "Spawn defer-event task (if motion or temperature features are set)"

    cfg_if::cfg_if! {
        if #[cfg(any(
            feature = "with-motion", feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"
        ))] {
            spawn_task(spawner, "defer task", tasks::task_defer::task_defer(processor.clone(), _defer_channel));
        }
    }

    //#endregion

    //#region "Spawn control task"

    spawn_task(spawner, "control task", tasks::task_control::task_control(
            processor.clone(),
            processing::GCodeMultiplexedInputStream::new(
                #[cfg(feature = "with-serial-usb")]
                _context.serial_usb_rx_stream,
                #[cfg(feature = "with-serial-port-1")]
                _context.serial_port_1_rx_stream,
                #[cfg(feature = "with-serial-port-2")]
                _context.serial_port_2_rx_stream,
            ),
            #[cfg(feature = "with-print-job")]
            printer_controller.clone(),
            #[cfg(feature = "with-sd-card")]
            sd_card_controller.clone(),
        ));

    //#endregion

    //#region "Spawn integration task (if integration-test is set)"

    cfg_if::cfg_if! {
        if #[cfg(any(test, feature = "integration-test"))] {
            spawn_task(spawner, "integration task", tasks::task_integration::task_integration(
                processor.clone(),
                #[cfg(feature = "with-sd-card")]
                sd_card_controller.clone(),
                #[cfg(feature = "with-print-job")]
                printer_controller.clone()
            ));
        }
    }

    //#endregion

    processor
}

//#region "Panic handling"

cfg_if::cfg_if! {
    if #[cfg(not(feature = "native"))] {
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-defmt")] {
                #[allow(unused)]
                use defmt_rtt as _;

                /// Reports only the panic location. Printing the message (as panic-probe's
                /// `print-defmt` does) keeps `core::fmt` and the formatting of every panic
                /// payload in the image (float/char/str Debug, unicode tables...): ~20 KB.
                #[panic_handler]
                fn panic(info: &core::panic::PanicInfo) -> ! {
                    match info.location() {
                        Some(l) => defmt::error!("panicked at {=str}:{=u32}", l.file(), l.line()),
                        None => defmt::error!("panicked"),
                    }
                    // As panic-probe: a HardFault tells the debug probe (probe-rs) the program ended
                    #[cfg(target_arch = "arm")]
                    unsafe { core::arch::asm!("udf #0", options(noreturn)) }
                    #[cfg(not(target_arch = "arm"))]
                    loop {}
                }
            }
            else {
                #[panic_handler]
                fn panic(_info: &core::panic::PanicInfo) -> ! {
                    loop {}
                }
            }
        }
    }
}

//#endregion
