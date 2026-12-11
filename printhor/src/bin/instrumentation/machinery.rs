//! A minimal context for s-plot

use crate::hwa;
use hwa::HwiContract;

#[allow(unused)]
use hwa::RawHwiResource;

pub(crate) struct SplotContext {
    #[allow(unused)]
    pub event_bus: hwa::types::EventBus,
    pub motion_planner: hwa::controllers::MotionPlanner,
    /// The events of the deferred commands (the firmware drains it in `task_defer`): whoever
    /// drives the planner must drain it, or the planner blocks once it is full
    pub defer_channel: hwa::GenericDeferChannel<<hwa::Contract as HwiContract>::DeferChannelMutexType>,
}

pub(crate) async fn init_splot(spawner: embassy_executor::Spawner) -> SplotContext {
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

    let _context = hwa::Contract::init(spawner).await;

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

    SplotContext {
        event_bus,
        motion_planner,
        defer_channel: _defer_channel,
    }
}

/// The machine of the plotting tools (`s_plot`, `laser_plot`, `milling_plot`): the motion defaults of the board, at
/// its homing point. Also before every run. The X/Y limits can be overridden through the
/// environment variables `<env_prefix>_SPEED_XY`, `_ACCEL_XY`, `_JERK_XY` and `_CORNER_DV`
#[allow(unused_variables)]
pub(crate) fn configure_plot_machine(motion_planner: &hwa::controllers::MotionPlanner, _env_prefix: &str) {
    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            // The motion defaults of the SKR Mini E3 V3 as an FDM printer (`skr_mini_e3_v3_fdm`, the
            // cartesian branch of hwi-boards/printhor-hwi_skr_mini_e3/src/board_stm32g0/mod.rs: keep
            // them in sync), so that the plot shows what that machine executes. The X/Y limits can
            // be overridden to tune them: <prefix>_SPEED_XY (mm/s), <prefix>_ACCEL_XY (mm/s²) and
            // <prefix>_JERK_XY (mm/s³); the jerk is also set by the job (M800 J). <prefix>_CORNER_DV
            // (mm/s) overrides the largest velocity jump at a junction (M205 X). The prefix is the
            // tool's: S_PLOT (s_plot), LASER_PLOT (laser_plot), MILLING_PLOT (milling_plot).
            // To reproduce the board exactly, build with its motion constants, axes and chaining:
            //   SEGMENT_QUEUE_SIZE=40 MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY=100 \
            //   STEP_PLANNER_CLOCK_FREQUENCY=50000 cargo run --profile release --bin s_plot \
            //   --no-default-features --features native,cartessian-fdm,s-plot-bin,with-motion-chaining
            // `<prefix>_<name>`, e.g. S_PLOT_SPEED_XY
            let env_f32 = |name: &str, default: f32| -> f32 {
                std::env::var(format!("{}_{}", _env_prefix, name))
                    .ok()
                    .and_then(|v| v.parse::<f32>().ok())
                    .unwrap_or(default)
            };
            let (speed_xy, accel_xy, jerk_xy) = (
                env_f32("SPEED_XY", 600.0),
                env_f32("ACCEL_XY", 3000.0),
                env_f32("JERK_XY", 40000.0),
            );
            hwa::info!("[{}] X/Y limits: {} mm/s, {} mm/s², {} mm/s³", _env_prefix.to_ascii_lowercase(), speed_xy, accel_xy, jerk_xy);
            let with_xy = |mut v: hwa::math::TVector<hwa::math::Real>, xy: f32| {
                v.set_coord(hwa::CoordSel::X | hwa::CoordSel::Y, Some(hwa::math::Real::from_f32(xy)));
                v
            };
            let cfg = motion_planner.motion_config();

            cfg.set_max_speed(with_xy(hwa::make_vector_real!(x=600.0, y=600.0, z=20.0, e=100.0), speed_xy));
            cfg.set_max_accel(with_xy(hwa::make_vector_real!(x=3000.0, y=3000.0, z=500.0, e=3000.0), accel_xy));
            cfg.set_max_jerk(with_xy(hwa::make_vector_real!(x=40000.0, y=40000.0, z=20000.0, e=200000.0), jerk_xy));
            cfg.set_corner_speed_change(hwa::math::Real::from_f32(env_f32("CORNER_DV", 7.0)));
            cfg.set_default_travel_speed(hwa::make_real!(300.0));

            // Full steps per mm and micro-steps: 80 steps/mm on X and Y, 400 on Z and E
            cfg.set_space_units_per_world_unit(hwa::make_vector_real!(x=10.0, y=10.0, z=50.0, e=50.0));
            cfg.set_micro_steps_per_axis(hwa::make_vector!(x=8, y=8, z=8, e=8));

            cfg.set_world_center(hwa::make_vector_real!(x=105.0, y=105.0, z=105.0));
            cfg.set_world_size(hwa::make_vector_real!(x=237.3, y=223.0, z=220.0));
            cfg.set_tool_offset(hwa::make_vector_real!(x=0.0, y=0.0, z=0.0));
            cfg.set_probe_offset(hwa::make_vector_real!(x=33.0, y=-4.0, z=-3.9));

            cfg.set_flow_rate(100);
            cfg.set_speed_rate(100);

            // Compute min speed. Really useful because of discretion effects
            cfg.compute_min_speed();

            // No modal feed rate (the last F of the previous run would apply to the first moves)
            motion_planner.motion_status().reset_feed_rate();

            // No home offsets (a job may leave them set: M206)
            cfg.update_home_offset(&hwa::math::TVector::new_with_coord(
                hwa::CoordSel::motion_relevant_axis(),
                Some(hwa::math::ZERO),
            ));

            // Make homing unneeded: at the homing point of the board (X -17.3, Y -21, Z 0)
            hwa::info!("Virtually homing");
            {
                let position = hwa::controllers::Position::new_with_world_projection(
                    &hwa::make_vector_real!(x=-17.3, y=-21.0, z=0.0),
                );
                motion_planner
                    .motion_status()
                    .update_last_planned_position(0, &position);
                motion_planner
                    .motion_status()
                    .update_current_position(0, &position);
            }
        }
    }

}
