//! Interpolator Step algorithm.
//!
//! The IS algorithm works the following way:
//! - Try to retrieve an execution-ready motion segment from the motion queue
//!   - If no motion segment is present within [`STEPPER_INACTIVITY_TIMEOUT`] seconds, disable all steppers
//!   - If motion segment is execution-ready, dequeue it and then:
//!     - Enable all steppers
//!     - Evaluate the motion profile displacement at [`Contract::STEP_PLANNER_CLOCK_FREQUENCY`]
//!     - Compute number of steps to do in each axis (independently)
//!     - Compute pulse rate across each axis (independently) and construct an iterator leveraging [`MultiTimer`](hwa::controllers::motion_control::MultiTimer)
//!     - Consume a micro-segment until iterator is exhausted
//!
//! TODO: This is a work still in progress

use crate::{hwa, motion};

use embassy_time::Duration;
use hwa::controllers::{ConsumedPlan, ExecPlan};
use hwa::controllers::motion_control::STEP_DRIVER;
use hwa::controllers::motion_control::motion_metrics as metrics;
use hwa::math;
use motion::MicroSegmentInterpolator;
#[allow(unused)]
use motion::MotionProfile;
use motion::HybridMotionProfile;
use motion::SegmentSampler;

use hwa::math::{CoordSel, Real, TVector};
#[allow(unused)]
use hwa::{Contract, HwiContract};
use hwa::{EventFlags, EventStatus};

///
/// This constant defines the duration of inactivity after which the stepper motors
/// are automatically disabled to save power and prevent overheating.
///
/// # Value
/// The timeout is set to [STEPPER_INACTIVITY_TIMEOUT] seconds, represented using `embassy_time::Duration`.
///
/// # Usage
/// This constant is used in the stepper motor control task to determine the period
/// of inactivity before disabling the stepper motors. When no motion segment is
/// retrieved within this duration, they are turned off automatically.
///
/// # Effect on Task Behavior
/// In the `task_stepper` routine, this timeout plays a crucial role. If no motion
/// segment is available within this [STEPPER_INACTIVITY_TIMEOUT] seconds window, the routine will automatically
/// disable the stepper motors. This means that:
/// - **Energy Savings**: Steppers are not left running indefinitely when they are not needed, saving energy.
/// - **Overheating Prevention**: Prevents the steppers from overheating due to continuous power being applied without motion.
/// - **Safety**: Ensures that the system does not remain in an unintended state.
///
/// # Example
/// ```
/// if embassy_time::with_timeout(STEPPER_INACTIVITY_TIMEOUT, /* some async operation */).await.is_err() {
///     // Disable steppers here
/// }
/// ```
#[cfg(not(test))]
const STEPPER_INACTIVITY_TIMEOUT: Duration = Duration::from_secs(10);
/// Shorter in the tests (native simulator), so that the park scenarios do not wait 10 s
#[cfg(test)]
const STEPPER_INACTIVITY_TIMEOUT: Duration = Duration::from_secs(3);

/// Whether something consumes the step queue (the stepper ticker, or the motion broadcast). When
/// not, the moves are planned and tracked, but executed virtually (see `task_stepper`)
const HAS_STEP_ACTUATOR: bool =
    cfg!(any(feature = "with-motion-stepper", feature = "with-motion-broadcast"));

// This constant defines the period for generating the stepper planner micro segments.
//
// # Value
// The period is defined in microseconds (`us`) and is determined by the `STEPPER_PLANNER_MICROSEGMENT_FREQUENCY`
//
// # Usage
// This constant is pivotal in the stepper task to dictate the intervals at which micro-segments are evaluated.
// It is a core part of the stepping pulse generation process.
//
// # Effect on Task Behavior
// The period influences the following aspects of the task:
// - **Precision**: Shorter periods mean higher frequency evaluation, leading to more precise control over motion segments and thus finer control of the stepping motors.
// - **Latency**: Directly affects the responsiveness of the stepper control; shorter periods can lead to more immediate adjustments.
// - **Performance**: A very short period increases the computational load on the CPU as the micro-segments need to be processed more frequently.
//
// In practical terms, this means:
// - If `STEPPER_PLANNER_MICROSEGMENT_PERIOD_US` is too large, motion might be less smooth and precise, with potential jitters.
// - If it's too small, the system might become CPU-bound and could miss steps or react slower to changes in motion segments.
//
// # Example
// ```rust
// let micro_segment_period_secs: Real = Real::from_lit(STEPPER_PLANNER_MICROSEGMENT_PERIOD_US as i64, 6);
// // Used in task_stepper to control stepper motor behavior
// ```
pub const STEPPER_PLANNER_MICROSEGMENT_PERIOD_US: u32 =
    1_000_000 / Contract::MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY;

///
/// This constant defines the period in microseconds for generating the clock ticks
/// used by the stepper planner.
///
/// # Value
/// The period is defined in microseconds (`us`) and is determined by the
/// `STEPPER_PLANNER_CLOCK_FREQUENCY` value.
///
/// # Usage
/// This constant is essential in the `task_stepper` routine as it dictates the clock
/// frequency used for timing the stepper motor pulses.
///
/// # Effect on Task Behavior
/// The clock period has a significant impact on the execution of the `task_stepper` routine:
/// - **Timing Precision**: A shorter clock period implies higher frequency, thus
///   providing more precise timing control over the stepper movements.
/// - **System Load**: Very short clock periods can increase the computational load
///   on the CPU, as the task needs to handle more clock interrupts per second.
/// - **Motion Smoothness**: Appropriate clock period settings can help achieve smoother
///   stepper motor movements, reducing the risk of jerky or uneven motion.
///
/// In more practical terms:
/// - If `STEPPER_PLANNER_CLOCK_PERIOD_US` is set too large, the control over the stepping
///   process becomes coarser, potentially resulting in less smooth motor operation.
/// - Conversely, if it is too small, the CPU may become overwhelmed with clock interrupts,
///   impacting overall system performance.
///
/// # Example
/// ```rust
/// let clock_period = STEPPER_PLANNER_CLOCK_PERIOD_US;
/// // Use this value in timing calculations for stepper control
/// ```
pub const STEPPER_PLANNER_CLOCK_PERIOD_US: u32 = 1_000_000 / Contract::STEP_PLANNER_CLOCK_FREQUENCY;

/// The time the pressure advance builds (or releases) the lead mismatch of a segment in, at its
/// start: two sampling windows (see `motion::PressureAdvance::begin`). The start of an extrusion
/// after a travel or a retraction gets its lead that soon, instead of along the whole move
#[cfg(feature = "with-pressure-advance")]
pub const PRESSURE_ADVANCE_BUILD_US: u32 = 2 * STEPPER_PLANNER_MICROSEGMENT_PERIOD_US;

/// This asynchronous task manages the steps of the stepper motors
/// based on motion segments from the motion queue.
///
/// # Arguments
///
/// * `event_bus` - Reference to the event bus for handling events.
/// * `motion_planner` - Reference to the motion planner controller.
/// * `_watchdog` - Reference to the watchdog controller.
///
/// # Behavior
///
/// - Waits for the `ATX_ON` signal to proceed.
/// - Disables steppers upon inactivity or `SYS_ALARM`.
/// - Retrieves and processes motion segments to drive the stepper motors.
/// - Handles homing procedure if no segments are available.
/// - This task feeds watchdog to ensure no reset happen due high CPU starvation when feed rate is very high
///
/// This function runs indefinitely and controls the stepper motors
/// according to the motion planning profile.
#[embassy_executor::task]
pub async fn task_stepper(
    event_bus: hwa::types::EventBus,
    motion_planner: hwa::controllers::MotionPlanner,
    _watchdog: hwa::types::WatchDogController,
) {
    let mut steppers_off = true;
    // The layer fan in dynamic mode (M106 D1), as delivered to the step executor (in G-code order,
    // see `deliver_tools`): only then do the windows carry their fan speed ratio (see `fan_scale`).
    // Its cost (a product and a conversion per window: ~8 µs on the SKR soft-float) is paid only
    // while the mode is on
    #[cfg(feature = "with-fan-layer")]
    let mut fan_dynamic = false;
    // The scale of the fan speed ratio of the windows (the speed of its full power), converted once
    #[cfg(feature = "with-fan-layer")]
    let fan_ratio_scale = hwa::controllers::fan_speed_ratio_scale();

    let micro_segment_period_secs: Real =
        Real::from_lit(STEPPER_PLANNER_MICROSEGMENT_PERIOD_US as i64, 6).rdp(6);
    // The pressure advance build time (s), converted once
    #[cfg(feature = "with-pressure-advance")]
    let pressure_advance_build_s = Real::from_lit(PRESSURE_ADVANCE_BUILD_US as i64, 6);

    let _sampling_time: Real = Real::from_lit(STEPPER_PLANNER_CLOCK_PERIOD_US as i64, 6).rdp(6);

    motion_planner.start(&event_bus).await;

    if !HAS_STEP_ACTUATOR {
        hwa::warn!(
            "[task_stepper] No step actuator (with-motion-stepper/with-motion-broadcast): moves are executed virtually"
        );
    }

    STEP_DRIVER.setup(
        motion_planner
            .motion_driver()
            .lock()
            .await
            .step_actuator()
            .clone(),
    );
    // The tool outputs switched by the step executor (see `hwa::controllers::ToolActions`)
    STEP_DRIVER.setup_tools(tool_outputs(&motion_planner).await);

    #[allow(unused_mut)]
    let mut _s = event_bus.subscriber().await;

    hwa::info!(
        "[task_stepper] Number of axis: {}. Segment sampling: {} Hz ({} us period). Micro-segment interpolation: {} Hz ({} us period)",
        CoordSel::num_axis(),
        Contract::MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY,
        STEPPER_PLANNER_MICROSEGMENT_PERIOD_US,
        Contract::STEP_PLANNER_CLOCK_FREQUENCY,
        STEPPER_PLANNER_CLOCK_PERIOD_US,
    );

    #[cfg(feature = "with-e-axis")]
    hwa::info!("Extruder enabled");

    event_bus
        .publish_event(EventStatus::containing(EventFlags::MOV_QUEUE_EMPTY))
        .await;

    cfg_if::cfg_if! {
        if #[cfg(feature="verbose-timings")] {
            //let mut global_timer = embassy_time::Instant::now();
        }
    }

    // Metrics: when the previous segment ended, if nothing was queued behind it (the wait for the
    // next one is a gap in the motion)
    #[allow(unused_mut, unused_variables)]
    let mut _starving_since: Option<u64> = None;

    // The extruder lead carried across the segments (see `motion::pressure_advance`), its rounding
    // residue included
    #[cfg(feature = "with-pressure-advance")]
    let mut pressure_advance = motion::PressureAdvance::new();
    // Where the extruder motor is relative to its nominal position (steps, within ±½): the rounding
    // residue, carried from segment to segment (the motion status restarts the extruder position
    // from zero at every segment, so it can not be derived from the position as for the other
    // axes). With pressure advance, it is its lead
    #[cfg(all(feature = "with-e-axis", not(feature = "with-pressure-advance")))]
    let mut extruder_residue = math::ZERO;

    // The shaped motion of X and Y across the segments (see `motion::input_shaping`)
    #[cfg(feature = "with-input-shaping")]
    let mut input_shaper = motion::InputShaper::new(STEPPER_PLANNER_CLOCK_PERIOD_US);

    // The position of the motors: whole steps since an anchor, so that the floating point position
    // never accumulates rounding errors along a job (see `motion::MotorPosition`)
    let mut motor_position = motion::MotorPosition::new();

    loop {
        let consumed = match embassy_time::with_timeout(
            STEPPER_INACTIVITY_TIMEOUT,
            motion_planner.next_plan(&event_bus),
        )
        .await
        {
            Err(_) => {
                // Timeout
                let moves_left = motion_planner.num_queued().await;
                #[cfg(feature = "trace-commands")]
                hwa::info!(
                    "[trace-commands] [task_stepper] Timeout. Queue size: {}",
                    moves_left
                );
                if !steppers_off {
                    park(&motion_planner).await;
                    steppers_off = true;
                }
                #[cfg(test)]
                if crate::tasks::task_integration::INTEGRATION_STATUS.signaled() {
                    hwa::info!("[task_stepper] Ending gracefully");
                    return ();
                }
                ConsumedPlan {
                    moves_left,
                    tools: hwa::controllers::ToolActions::NONE,
                    order_num: 0,
                }
            }
            Ok(ExecPlan::Segment(_, _channel, _order_num))
                if motion_aborted() || event_bus.has_flags(EventFlags::SYS_ALARM).await =>
            {
                hwa::debug!("[task_stepper] order_num:{:?} Segment discarded", _order_num);
                // The motors stop where the shaped motion left them
                #[cfg(feature = "with-input-shaping")]
                abort_shaping(&mut input_shaper, &motion_planner);
                motion_planner.consume_current_plan(&event_bus).await
            }
            Ok(ExecPlan::Segment(mut segment, _channel, _order_num)) => 'segment: {
                #[cfg(all(test, feature = "native"))]
                segment_trace::record(&segment, _order_num);
                // Metrics: the gap since the previous segment ran out of queue (bounded: a longer
                // wait is the machine being idle, not starving)
                let _t_fetch = metrics::now_us();
                if let Some(since) = _starving_since.take() {
                    let gap = _t_fetch.saturating_sub(since);
                    if gap < 1_000_000 {
                        metrics::record_starved_gap(gap);
                    }
                }
                metrics::set_motion_active(true);
                #[cfg(feature = "motion-metrics")]
                metrics::record_lookahead(motion_planner.num_queued().await.saturating_sub(1));
                // Process segment plan. Only when the machine is ready (power on, drivers
                // configured): waited for, bounded
                if !wait_motion_ready(&mut _s, &event_bus, &motion_planner).await {
                    hwa::warn!("[task_stepper] order_num:{:?} Segment discarded (not ready)", _order_num);
                    metrics::set_motion_active(false);
                    #[cfg(feature = "with-input-shaping")]
                    abort_shaping(&mut input_shaper, &motion_planner);
                    break 'segment motion_planner.consume_current_plan(&event_bus).await;
                }

                #[cfg(feature = "verbose-timings")]
                let t0 = embassy_time::Instant::now();
                #[cfg(feature = "verbose-timings")]
                let mut tq = 0;

                #[cfg(any(feature = "debug-motion", feature = "debug-position"))]
                hwa::debug!(
                    "[task_stepper] order_num:{:?} Commiting segment",
                    _order_num
                );

                let current_real_pos = motion_planner.motion_status().get_current_position();

                #[cfg(feature = "debug-motion")]
                hwa::info!(
                    "[task_stepper] order_num:{:?} Current real position is: world [{:#?}] {}",
                    _order_num,
                    current_real_pos.world_pos,
                    Contract::WORLD_UNIT_MAGNITUDE,
                );
                #[cfg(any(feature = "debug-motion", feature = "debug-position"))]
                hwa::info!(
                    "[task_stepper] order_num:{:?} Current real position is: space [{:#?}] {}",
                    _order_num,
                    current_real_pos.space_pos,
                    Contract::SPACE_UNIT_MAGNITUDE,
                );

                #[cfg(any(feature = "debug-motion", feature = "debug-position"))]
                hwa::info!(
                    "[task_stepper] order_num:{:?} Planned src: [{:#?}] dest: [{:#?}] {}",
                    _order_num,
                    segment.src_pos,
                    segment.dest_pos,
                    Contract::SPACE_UNIT_MAGNITUDE,
                );
                #[cfg(feature = "debug-motion")]
                hwa::info!(
                    "[task_stepper] order_num:{:?} MotionPlan dequeued. vector displacement space: [{:#?}] {}, speed: [ vin: {:?}, vout: {:?} ]",
                    _order_num,
                    segment.unit_vector_dir * segment.displacement_su,
                    Contract::SPACE_UNIT_MAGNITUDE,
                    segment.speed_enter_su_s,
                    segment.speed_exit_su_s,
                );

                let position_offset = segment.src_pos - current_real_pos.space_pos;
                #[cfg(any(
                    feature = "debug-motion",
                    feature = "debug-position",
                    feature = "debug-position-deviation"
                ))]
                hwa::info!(
                    "[task_stepper] order_num:{:?} Correcting offset [{:?}] {}",
                    _order_num,
                    position_offset,
                    Contract::SPACE_UNIT_MAGNITUDE,
                );
                if !position_offset.abs().bounded_by(&TVector::one()) {
                    hwa::warn!(
                        "[task_stepper] order_num:{:?} Too much offset to correct",
                        _order_num
                    )
                }
                // The real position is at a step (the closest one to the ideal position where the
                // previous segment ended). Of the deviation of the motion axes, only whole steps
                // redirect the segment: the fraction (within ±½ step) is handed to the
                // interpolator, so that the motors follow the ideal segment instead of a segment
                // shifted by that fraction (which, on short segments such as those of arcs and
                // splines, adds up to one step of path error). The extruder is corrected as before.
                let deviation_spu: TVector<Real> = motion_planner
                    .motion_config()
                    .get_units_per_space_magnitude()
                    * motion_planner.motion_config().get_micro_steps_as_vector();
                // The step count of the motors goes on from here, unless someone else set the
                // position (homing, G92, M206) or the steps per unit changed (M92)
                motor_position.sync(&current_real_pos.space_pos, &deviation_spu);
                let motion_axes = CoordSel::motion_relevant_axis();
                // Per axis: the deviation fixed by redirecting the segment (whole steps, beyond one:
                // see `motion::split_start_deviation`) and the remaining fraction (in steps)
                let mut whole_deviation = position_offset;
                let mut fraction_steps: TVector<Real> = TVector::new();
                position_offset.foreach_values(|coord, offset| {
                    if let (true, Some(spu)) = (motion_axes.contains(coord), deviation_spu.get_coord(coord)) {
                        if spu.is_defined_positive() {
                            let (whole, fraction) = motion::split_start_deviation(*offset * spu);
                            whole_deviation.set_coord(
                                coord,
                                Some(if whole == math::ZERO { math::ZERO } else { whole / spu }),
                            );
                            fraction_steps.set_coord(coord, Some(fraction));
                        }
                    }
                });
                segment.fix_deviation(&whole_deviation);
                // In the direction of motion of each axis: (src - real) along the axis direction
                let start_offset_steps = segment.unit_vector_dir.map_values(|coord, dir| {
                    let f = fraction_steps.get_coord(coord)?;
                    Some(if dir < math::ZERO { -f } else { f })
                });

                #[cfg(feature = "debug-motion")]
                hwa::info!(
                    "[task_stepper] order_num:{:?} MotionPlan refined. vector displacement space: [{:#?}] {}, speed: [ vin: {:?}, vout: {:?} ]",
                    _order_num,
                    segment.unit_vector_dir * segment.displacement_su,
                    Contract::SPACE_UNIT_MAGNITUDE,
                    segment.speed_enter_su_s,
                    segment.speed_exit_su_s,
                );

                #[cfg(feature = "verbose-timings")]
                let t_calc = embassy_time::Instant::now();

                // Compute the Motion Profile
                let _t_profile = metrics::now_us();
                let _profile = HybridMotionProfile::compute(
                    segment.displacement_su,
                    segment.speed_enter_su_s,
                    segment.speed_exit_su_s,
                    #[cfg(feature = "with-motion-chaining")]
                    segment.accel_enter_su_s,
                    #[cfg(feature = "with-motion-chaining")]
                    segment.accel_exit_su_s,
                    &segment.constraints,
                    false,
                );
                metrics::record_profile(metrics::now_us().saturating_sub(_t_profile));
                match _profile {
                    Ok(trajectory) => {
                        #[cfg(feature = "debug-motion")]
                        hwa::info!(
                            "[task_stepper] order_num:{:?} Trajectory computed. linear displacement: {:?} time: {:?} vlim: {:?}",
                            _order_num,
                            trajectory.end_pos(),
                            trajectory.end_time(),
                            trajectory.v_lim,
                        );

                        // The relevant coords (those that will move)
                        let mut relevant_coords = CoordSel::empty();
                        // The relevant coords that will move forward
                        let mut relevant_coords_dir_fwd = CoordSel::empty();

                        segment.unit_vector_dir.foreach_values(|coord, val| {
                            relevant_coords.set(coord, !val.is_negligible());
                            relevant_coords_dir_fwd.set(coord, val.is_defined_positive());
                        });
                        hwa::debug!("Relevant coords: [{:?}]", relevant_coords);
                        hwa::debug!("Relevant coords_dir_fwd: [{:?}]", relevant_coords_dir_fwd);

                        #[cfg(any(
                            feature = "debug-motion",
                            feature = "debug-motion-displacement"
                        ))]
                        hwa::info!(
                            "[task_stepper] order_num:{:?} Trajectory: [ src: [{:?}] dest: [{:?}] {} ] v0: {:?} v1: {:?} vlim: {:?}",
                            _order_num,
                            segment
                                .src_pos
                                .with_coord(relevant_coords.complement(), None),
                            segment
                                .dest_pos
                                .with_coord(relevant_coords.complement(), None),
                            Contract::SPACE_UNIT_MAGNITUDE,
                            segment.speed_enter_su_s,
                            segment.speed_exit_su_s,
                            trajectory.v_lim,
                        );

                        cfg_if::cfg_if! {
                            if #[cfg(feature="assert-motion")] {
                                let mut steps_to_advance: TVector<u32> = TVector::zero();
                                let mut steps_advanced: TVector<u32> = TVector::zero();
                            }
                        }

                        // Steps per world unit ratio (the one the deviation was measured with)
                        let steps_per_su: TVector<Real> = deviation_spu;

                        #[cfg(feature = "with-motion-broadcast")]
                        let mut delta = hwa::MotionDelta::new();

                        // Pressure advance: the extruder steps, when the segment carries a lead
                        // (see `motion::pressure_advance`). The interpolator moves the other axes
                        #[cfg(feature = "with-pressure-advance")]
                        let mut extruder_advance = pressure_advance.begin(
                            // The K the move was planned with (M900/M572 in G-code order)
                            segment.pressure_advance_k,
                            &segment.unit_vector_dir,
                            segment.displacement_su,
                            steps_per_su.get_coord(CoordSel::E).unwrap_or(math::ZERO),
                            trajectory.eval_velocity(math::ZERO),
                            trajectory.eval_acceleration(math::ZERO),
                            STEPPER_PLANNER_CLOCK_PERIOD_US,
                            pressure_advance_build_s,
                        );
                        // The axes moved by the interpolator, and the steppers enabled
                        #[cfg(feature = "with-pressure-advance")]
                        let (interpolated_coords, stepper_enable_flags) =
                            match extruder_advance.is_some() {
                                true => (
                                    relevant_coords.difference(CoordSel::E),
                                    relevant_coords.union(CoordSel::E),
                                ),
                                false => (relevant_coords, relevant_coords),
                            };
                        #[cfg(not(feature = "with-pressure-advance"))]
                        let (interpolated_coords, stepper_enable_flags) =
                            (relevant_coords, relevant_coords);

                        let mut segment_iterator =
                            SegmentSampler::new(&trajectory, micro_segment_period_secs);

                        // The extruder moved by the interpolator starts where the previous segment
                        // left it relative to its nominal position (in its direction of motion)
                        #[cfg(feature = "with-e-axis")]
                        let extruder_dir = match interpolated_coords.contains(CoordSel::E) {
                            true => segment.unit_vector_dir.get_coord(CoordSel::E),
                            false => None,
                        };
                        #[cfg(feature = "with-e-axis")]
                        let start_offset_steps = match extruder_dir {
                            Some(u) => {
                                #[cfg(feature = "with-pressure-advance")]
                                let residue = pressure_advance.lead_steps();
                                #[cfg(not(feature = "with-pressure-advance"))]
                                let residue = extruder_residue;
                                start_offset_steps.with_coord(
                                    CoordSel::E,
                                    Some(if u < math::ZERO { residue } else { -residue }),
                                )
                            }
                            None => start_offset_steps,
                        };

                        let mut micro_segment_interpolator =
                            MicroSegmentInterpolator::new_with_start_offset(
                                segment
                                    .unit_vector_dir
                                    .with_coord(interpolated_coords.complement(), None)
                                    .abs(),
                                segment.displacement_su,
                                steps_per_su.with_coord(interpolated_coords.complement(), None),
                                start_offset_steps,
                            );

                        // Input shaping: the X and Y steps of the interpolator (the commanded
                        // motion) are replaced by the shaped ones (see `motion::input_shaping`)
                        #[cfg(feature = "with-input-shaping")]
                        let shaping = input_shaper.begin(
                            &motion_planner.motion_config().get_input_shaping(),
                            &segment.unit_vector_dir,
                            &steps_per_su,
                            &start_offset_steps,
                            trajectory.eval_velocity(math::ZERO),
                        );
                        // The shaper times the steps of its axes: the interpolator only counts them
                        #[cfg(feature = "with-input-shaping")]
                        if shaping {
                            micro_segment_interpolator.set_counts_only(input_shaper.shaped_axes());
                        }
                        // The tool actions follow the head, which lags behind the commanded motion
                        // while shaping (see `SoftTimer::set_tool_delay_us`)
                        #[cfg(feature = "with-input-shaping")]
                        STEP_DRIVER.set_tool_delay_us(input_shaper.tool_delay_us());
                        #[cfg(feature = "with-input-shaping")]
                        let stepper_enable_flags = match shaping {
                            true => stepper_enable_flags.union(CoordSel::X | CoordSel::Y),
                            false => stepper_enable_flags,
                        };

                        #[cfg(feature = "verbose-timings")]
                        hwa::info!(
                            "[task_stepper] order_num:{:?} Trajectory computation took: {} us. displacement: {:?} {} in {:?} s",
                            _order_num,
                            t_calc.elapsed().as_micros(),
                            trajectory.end_pos(),
                            Contract::SPACE_UNIT_MAGNITUDE,
                            trajectory.end_time(),
                        );
                        #[cfg(feature = "verbose-timings")]
                        let t_bus = embassy_time::Instant::now();
                        event_bus
                            .publish_event(EventStatus::containing(EventFlags::MOVING))
                            .await;
                        // Without a step actuator (no stepper nor broadcast) nothing drains the
                        // step queue: moves are executed virtually (as in dry run) so the system
                        // keeps progressing instead of waiting forever
                        let do_dry_run = !HAS_STEP_ACTUATOR
                            || event_bus.has_flags(EventFlags::DRY_RUN).await;
                        if steppers_off {
                            #[cfg(feature = "trace-commands")]
                            hwa::info!("[trace-commands] Powering steppers on");
                            unpark(&motion_planner, false).await;
                        }
                        steppers_off = false;
                        #[cfg(feature = "verbose-timings")]
                        hwa::info!(
                            "[task_stepper] order_num:{:?} Status update took: {} us",
                            _order_num,
                            t_bus.elapsed().as_micros()
                        );

                        ////
                        //// TRAJECTORY INTERPOLATION START
                        ////
                        #[cfg(feature = "debug-motion")]
                        hwa::debug!(
                            "[task_stepper] order_num:{:?} Trajectory interpolation START",
                            _order_num
                        );

                        // The current micro-segment id
                        #[cfg(any(feature = "verbose-timings", feature = "with-motion-broadcast"))]
                        let mut micro_segment_id: u32 = 0;

                        // Profile velocity at the start of the current window (second-order DDA)
                        let mut v_window_start = trajectory.eval_velocity(math::ZERO);

                        // Laser dynamic power (M4): the mean speed of each window relative to the
                        // programmed one, in thousandths (`(v_start + v_end) · 500 / v_programmed`).
                        // None for the moves without a programmed speed (G0)
                        #[cfg(feature = "with-laser-or-spindle")]
                        let tool_ratio_scale = hwa::controllers::speed_ratio_scale(segment.speed_programmed_su_s);
                        // Layer fan dynamic power (M106 D1): the mean speed of each window
                        // relative to the speed of its full power, along the moves that extrude
                        // (the plastic it cools). None over the others (travel, retraction,
                        // rapids: the fan stays at its minimum), and while the fan is not in
                        // dynamic mode (nobody reads it)
                        #[cfg(all(feature = "with-fan-layer", feature = "with-e-axis"))]
                        let extruding = segment.unit_vector_dir.get_coord(CoordSel::E).is_some_and(|u| u > math::ZERO);
                        #[cfg(all(feature = "with-fan-layer", not(feature = "with-e-axis")))]
                        let extruding = segment.speed_programmed_su_s.is_defined_positive();
                        #[cfg(feature = "with-fan-layer")]
                        let fan_scale = match fan_dynamic && extruding {
                            // Of the head along its path (a Core-XY: not of the motors)
                            true => hwa::controllers::fan_segment_scale(fan_ratio_scale, &segment.unit_vector_dir),
                            false => None,
                        };

                        // Metrics: interpolation CPU time of the segment (push waits excluded)
                        let _t_interp = metrics::now_us();
                        #[allow(unused_mut)]
                        let mut _push_wait_us: u64 = 0;

                        // Micro-segments interpolation along segment
                        loop {
                            // Micro-segment start

                            hwa::trace!("Micro-segment START");

                            if motion_aborted() {
                                hwa::warn!(
                                    "[task_stepper] order_num:{:?} Motion aborted",
                                    _order_num
                                );
                                break;
                            }

                            if let Some(estimated_position) = segment_iterator.next() {
                                cfg_if::cfg_if! {
                                    if #[cfg(any(feature = "verbose-timings", feature = "with-motion-broadcast"))] {
                                        micro_segment_id += 1;
                                    }
                                }
                                cfg_if::cfg_if! {
                                    if #[cfg(feature = "with-motion-broadcast")] {
                                        delta.pos_wu = segment.src_pos + segment.unit_vector_dir * segment_iterator.current_position();
                                        delta.micro_segment_id = micro_segment_id;
                                        delta.micro_segment_time = segment_iterator.current_time() - segment_iterator.dt();
                                    }
                                }

                                #[cfg(feature = "verbose-timings")]
                                hwa::info!(
                                    "[task_stepper] order_num:{}|{} Trajectory micro-segment sampled at {:?} secs. dt = {:?} ds = {:?} v = {:?}",
                                    _order_num,
                                    micro_segment_id,
                                    segment_iterator.current_time(),
                                    segment_iterator.dt(),
                                    segment_iterator.ds(),
                                    segment_iterator.instant_velocity(),
                                );

                                // Exact integer window width (µs). The sampler never yields a zero-width
                                // window (short tails are merged), so no step can be dropped here.
                                let w = Real::from_lit(segment_iterator.dt_us().max(1) as i64, 0);
                                // Step rate ramps linearly from the profile velocity at the start
                                // of the window to the one at its end (continuous motor velocity).
                                let v_window_end = segment_iterator.current_speed();
                                #[cfg(feature = "with-laser-or-spindle")]
                                let speed_ratio = tool_ratio_scale.map(|scale| {
                                    hwa::controllers::window_speed_ratio(scale, v_window_start, v_window_end)
                                });
                                #[cfg(not(feature = "with-laser-or-spindle"))]
                                let speed_ratio = None;
                                #[cfg(feature = "with-fan-layer")]
                                let fan_speed_ratio = fan_scale.map_or(0, |scale| {
                                    hwa::controllers::window_speed_ratio(scale, v_window_start, v_window_end)
                                });
                                let _has_more = match micro_segment_interpolator
                                    .advance_to_with_velocity(
                                        estimated_position,
                                        w,
                                        v_window_start,
                                        v_window_end,
                                        STEPPER_PLANNER_CLOCK_PERIOD_US,
                                    )
                                {
                                    Ok(has_more) => {
                                        v_window_start = v_window_end;
                                        has_more
                                    }
                                    Err(_) => {
                                        hwa::error!(
                                            "[task_stepper] order_num:{:?} Unable to advance micro-segment (w = {:?} us)",
                                            _order_num,
                                            w
                                        );
                                        break;
                                    }
                                };
                                #[allow(unused_mut)]
                                let mut multi_timer = *micro_segment_interpolator.state();
                                #[allow(unused_mut)]
                                let mut dir_fwd = relevant_coords_dir_fwd;
                                #[cfg(feature = "with-pressure-advance")]
                                if let Some(advance) = extruder_advance.as_mut() {
                                    advance.advance(
                                        &mut multi_timer,
                                        estimated_position,
                                        v_window_end,
                                        segment_iterator.current_acceleration(),
                                        segment_iterator.dt_us().max(1) as u32,
                                    );
                                    dir_fwd.set(CoordSel::E, advance.forward());
                                }
                                #[cfg(feature = "with-input-shaping")]
                                if shaping {
                                    input_shaper.advance(
                                        &mut multi_timer,
                                        &mut dir_fwd,
                                        segment_iterator.dt_us().max(1) as u32,
                                        estimated_position,
                                        v_window_end,
                                    );
                                }

                                #[cfg(feature = "verbose-timings")]
                                hwa::info!(
                                    "[task_stepper] order_num:{:?}|{:?} Trajectory micro-segment advanced: {:?} {} {:?} steps",
                                    _order_num,
                                    micro_segment_id,
                                    micro_segment_interpolator
                                        .advanced_units()
                                        .map_nan_coords(relevant_coords, &math::ZERO),
                                    Contract::SPACE_UNIT_MAGNITUDE,
                                    micro_segment_interpolator
                                        .advanced_steps()
                                        .map_nan_coords(relevant_coords, &0),
                                );

                                cfg_if::cfg_if! {
                                    if #[cfg(feature="assert-motion")] {
                                        // Not `delta`: it would shadow the broadcast MotionDelta
                                        #[allow(unused_mut)]
                                        let mut window_steps = micro_segment_interpolator.delta;
                                        #[cfg(feature = "with-input-shaping")]
                                        if shaping {
                                            input_shaper.window_counts(&mut window_steps);
                                        }
                                        steps_to_advance += window_steps;
                                        #[cfg(feature = "with-pressure-advance")]
                                        if let Some(advance) = extruder_advance.as_ref() {
                                            steps_to_advance.increment(CoordSel::E, advance.count);
                                        }
                                    }
                                }

                                #[cfg(feature = "verbose-timings")]
                                let t1 = embassy_time::Instant::now();

                                let _t_push = metrics::now_us();
                                if !do_dry_run {
                                    STEP_DRIVER
                                        .push(
                                            _order_num,
                                            #[cfg(feature = "with-motion-broadcast")]
                                            delta,
                                            multi_timer,
                                            stepper_enable_flags,
                                            dir_fwd,
                                            speed_ratio,
                                            #[cfg(feature = "with-fan-layer")]
                                            fan_speed_ratio,
                                        )
                                        .await;
                                }
                                _push_wait_us += metrics::now_us().saturating_sub(_t_push);
                                #[cfg(feature = "verbose-timings")]
                                {
                                    tq += t1.elapsed().as_micros();
                                }
                                if !_has_more {
                                    break;
                                }
                            } else {
                                // No advance
                                break;
                            }
                            hwa::trace!("Micro-segment END");
                            // Microsegment end
                        }

                        // The lead the extruder ends the segment with (also when interrupted)
                        #[cfg(feature = "with-pressure-advance")]
                        if let Some(advance) = extruder_advance.as_ref() {
                            pressure_advance.end(advance);
                        }
                        // The residue the interpolator leaves the extruder with (also when
                        // interrupted: where its last window ended)
                        #[cfg(feature = "with-e-axis")]
                        if let Some(u) = extruder_dir {
                            if let Some(ahead) = micro_segment_interpolator
                                .deviation_steps(CoordSel::E, segment_iterator.current_position())
                            {
                                let residue = if u < math::ZERO { -ahead } else { ahead };
                                #[cfg(feature = "with-pressure-advance")]
                                pressure_advance.set_lead_steps(residue);
                                #[cfg(not(feature = "with-pressure-advance"))]
                                {
                                    extruder_residue = residue;
                                }
                            }
                        }

                        metrics::record_interp(
                            metrics::now_us()
                                .saturating_sub(_t_interp)
                                .saturating_sub(_push_wait_us),
                        );
                        metrics::record_push_wait(_push_wait_us);

                        ////
                        //// TRAJECTORY INTERPOLATION END
                        ////
                        #[cfg(feature = "debug-motion")]
                        hwa::debug!(
                            "[task_stepper] order_num:{:?} Trajectory interpolation END",
                            _order_num
                        );

                        #[cfg(feature = "debug-motion")]
                        let adv_steps = micro_segment_interpolator.advanced_steps();
                        #[cfg(feature = "debug-motion")]
                        let adv_pos = micro_segment_interpolator.advanced_units();

                        #[cfg(feature = "debug-motion")]
                        hwa::info!(
                            "[task_stepper] order_num:{:?} Trajectory advanced. vector displacement space: [{:#?}] {}, vlim: {:?} {}/s",
                            _order_num,
                            adv_pos,
                            Contract::SPACE_UNIT_MAGNITUDE,
                            trajectory.v_lim,
                            Contract::SPACE_UNIT_MAGNITUDE
                        );

                        #[cfg(feature = "debug-motion")]
                        hwa::info!(
                            "[task_stepper] order_num:{:?} Trajectory advanced. vector displacement space: [{:#?}] steps",
                            _order_num,
                            adv_steps.excluding_negligible()
                        );

                        cfg_if::cfg_if! {
                            if #[cfg(feature="assert-motion")] {
                                if !do_dry_run {
                                    cfg_if::cfg_if! {
                                        if #[cfg(feature="assert-motion")] {
                                            steps_advanced += STEP_DRIVER.flush().await;
                                        }
                                    }
                                    if steps_advanced != steps_to_advance {
                                        hwa::error!("[task_stepper] order_num:{:?} Motion assertion failure. Advanced: {:?} Expected: {:?}",
                                            _order_num, steps_advanced, steps_to_advance);
                                    }
                                }
                            }
                        }
                        {
                            #[cfg(feature = "debug-motion")]
                            hwa::info!(
                                "[task_stepper] order_num:{:?} Advanced space: [{:#?}] {} {:?} steps",
                                _order_num,
                                segment.unit_vector_dir.sign() * adv_pos,
                                Contract::SPACE_UNIT_MAGNITUDE,
                                micro_segment_interpolator.advanced_steps()
                            );
                            // The whole steps of the motion axes, signed: the new position is the
                            // anchor plus every step since (exact, see `motion::MotorPosition`)
                            let next_real_pos = motor_position.advance_along(
                                &micro_segment_interpolator.advanced_steps(),
                                &segment.unit_vector_dir,
                            );
                            let mut pos = current_real_pos.clone();
                            pos.update_from_space_coordinates(&next_real_pos);

                            #[cfg(feature = "debug-motion")]
                            hwa::info!(
                                "[task_stepper] order_num:{:?} Next real position: world [{:#?}] {}",
                                _order_num,
                                pos.world_pos,
                                Contract::WORLD_UNIT_MAGNITUDE,
                            );

                            #[cfg(any(feature = "debug-motion", feature = "debug-position"))]
                            hwa::info!(
                                "[task_stepper] order_num:{:?} Next real position: space [{:#?}] {}",
                                _order_num,
                                pos.space_pos,
                                Contract::SPACE_UNIT_MAGNITUDE,
                            );
                            motion_planner
                                .motion_status()
                                .update_current_position(_order_num, &pos);
                        }
                        // Interrupted: the motors stop where the shaped motion left them
                        #[cfg(feature = "with-input-shaping")]
                        if motion_aborted() {
                            abort_shaping(&mut input_shaper, &motion_planner);
                        }

                        let consumed = motion_planner.consume_current_plan(&event_bus).await;
                        #[allow(unused)]
                        let moves_left = consumed.moves_left;
                        // The motion stops (nothing queued behind): the shaped motion is completed
                        #[cfg(feature = "with-input-shaping")]
                        if moves_left == 0 {
                            flush_shaping(&mut input_shaper, &motion_planner, &event_bus, _order_num, steppers_off).await;
                        }
                        // The motion stops (nothing queued behind): the extruder lead is released
                        #[cfg(feature = "with-pressure-advance")]
                        if moves_left == 0 {
                            release_pressure(&mut pressure_advance, &event_bus, _order_num, steppers_off).await;
                        }
                        #[cfg(feature = "motion-metrics")]
                        {
                            let t_end = metrics::now_us();
                            // Integer conversions (no f64: soft-float on every board)
                            // TMPTRACE
                            hwa::debug!(
                                "TMPTRACE S t={} plan={} wall={} left={} vi={} vo={} s={}",
                                t_end as u32,
                                (trajectory.end_time() * math::ONE_MILLION).int(),
                                t_end.saturating_sub(_t_fetch) as u32,
                                moves_left,
                                (segment.speed_enter_su_s * Real::from_f32(10.0)).int(),
                                (segment.speed_exit_su_s * Real::from_f32(10.0)).int(),
                                (segment.displacement_su * math::ONE_THOUSAND).int()
                            );
                            metrics::record_segment(
                                (trajectory.end_time() * math::ONE_MILLION).int().max(0) as u64,
                                t_end.saturating_sub(_t_fetch),
                                (segment.displacement_su * math::ONE_THOUSAND).int().max(0) as u64,
                                segment.speed_exit_su_s.is_negligible(),
                            );
                            if moves_left == 0 {
                                // The queue ran out: what follows is a gap (or the end of the job)
                                metrics::set_motion_active(false);
                                _starving_since = Some(t_end);
                            }
                        }
                        event_bus
                            .publish_event(EventStatus::not_containing(EventFlags::MOVING))
                            .await;

                        cfg_if::cfg_if! {
                            if #[cfg(feature="verbose-timings")] {
                                use motion::MotionProfile;

                                //global_timer = embassy_time::Instant::now();
                                hwa::info!("[task_stepper] v_0: {:?}, v_lim: {:?}, v_1: {:?}; t: {:?}; dist: {{ [{:#?}] {}, |dist|: {:?} {}, steps: [{:#?}] }}; [{:?} moves left]",
                                    segment.speed_enter_su_s.rdp(3),
                                    trajectory.v_lim.rdp(3),
                                    segment.speed_exit_su_s.rdp(3),
                                    trajectory.end_time(),
                                    micro_segment_interpolator.advanced_units(),
                                    Contract::SPACE_UNIT_MAGNITUDE,
                                    micro_segment_interpolator.advanced_units().norm2().unwrap_or(math::ZERO).rdp(4),
                                    Contract::SPACE_UNIT_MAGNITUDE,
                                    micro_segment_interpolator.advanced_steps(),
                                    moves_left,
                                );
                                let t_tot = t0.elapsed().as_micros() as f32 / 1000000.0;
                                let t_qw = tq as f32 / 1000000.0;
                                hwa::debug!("end in {:?} s : {:?} - {:?}", t_tot - t_qw, t_tot, t_qw);
                            }
                        }
                        hwa::debug!("[task_stepper] MOTION_PLAN END ({} moves left)", moves_left);

                        consumed
                        // segment end
                    }
                    Err(_e) => {
                        hwa::error!("Unable to compute motion plan. Discarding. err: {:?}. Segment: {:?}", _e, segment);
                        let consumed = motion_planner.consume_current_plan(&event_bus).await;
                        event_bus
                            .publish_event(EventStatus::not_containing(EventFlags::MOVING))
                            .await;
                        consumed
                    }
                }
            }
            Ok(ExecPlan::Dwell(sleep_ms, _channel, _order_num)) => {
                // The head stops: the shaped motion is completed first
                #[cfg(feature = "with-input-shaping")]
                flush_shaping(&mut input_shaper, &motion_planner, &event_bus, _order_num, steppers_off).await;
                // The head stops: the extruder lead is released first
                #[cfg(feature = "with-pressure-advance")]
                release_pressure(&mut pressure_advance, &event_bus, _order_num, steppers_off).await;
                // Dwell. From the end of the motion queued before it (the steps still queued in
                // the step executor, and the tool actions among them), so that a dwell (G4)
                // lasts what was requested once the head is still, and M400 (a dwell of zero) is
                // answered once the motion really ended
                if !motion_aborted() {
                    STEP_DRIVER.flush().await;
                }
                if motion_aborted() {
                    hwa::debug!("[task_stepper] Dwell discarded (motion aborted)");
                } else if let Some(millis) = sleep_ms {
                    hwa::debug!("G4: Sleeping {} millis", millis);
                    embassy_time::Timer::after(Duration::from_millis(millis.into())).await;
                } else {
                    hwa::debug!("G4 Not sleeping");
                }
                let consumed = motion_planner.consume_current_plan(&event_bus).await;
                event_bus
                    .publish_event(EventStatus::not_containing(EventFlags::MOVING))
                    .await;
                consumed
            }
            Ok(ExecPlan::SetPosition(position, _channel, _order_num)) => {
                // SetPosition
                motion_planner
                    .motion_status()
                    .update_current_position(_order_num, &position);
                motion_planner.consume_current_plan(&event_bus).await
            }
            Ok(ExecPlan::Tools(_channel, _order_num)) => {
                // Tool actions queued alone: applied below, after the steps already queued
                motion_planner.consume_current_plan(&event_bus).await
            }
            #[cfg(feature = "with-homing")]
            Ok(ExecPlan::Homing(_channel, _order_num, plan)) => {
                // Homing
                hwa::debug!("Homing init");
                // The head stops: the shaped motion is completed first
                #[cfg(feature = "with-input-shaping")]
                flush_shaping(&mut input_shaper, &motion_planner, &event_bus, _order_num, steppers_off).await;
                // The head stops: the extruder lead is released first
                #[cfg(feature = "with-pressure-advance")]
                release_pressure(&mut pressure_advance, &event_bus, _order_num, steppers_off).await;

                let mut homing_failed = false;
                // A homing discarded by a stop (M410) before it moved: the machine is where the
                // moves before it left it, its position known as it was
                let mut position_kept = false;
                // Where the homing ended (native, its known coordinates): the expected point unless
                // it ran (dry run and debug skip leave the machine where it is assumed to be)
                #[allow(unused_mut)]
                let mut homed_native = plan.end;
                if motion_aborted() {
                    hwa::warn!("[task_stepper] Homing discarded (motion aborted)");
                    homing_failed = true;
                    position_kept = true;
                } else if !wait_motion_ready(&mut _s, &event_bus, &motion_planner).await {
                    hwa::warn!("[task_stepper] Homing discarded (not ready)");
                    homing_failed = true;
                } else if !event_bus.has_flags(EventFlags::DRY_RUN).await {
                    if steppers_off {
                        #[cfg(feature = "trace-commands")]
                        hwa::info!("[trace-commands] Powering steppers on");
                        unpark(&motion_planner, true).await;
                        steppers_off = false;
                    }
                    cfg_if::cfg_if! {
                        if #[cfg(feature="debug-skip-homing")] {
                            hwa::info!("Skipping homing for debug purposes");
                            // Do nothing
                        }
                        else {
                            match motion_planner.do_homing(_order_num, &plan, &event_bus).await {
                                Ok(native) => homed_native = native,
                                Err(_) => {
                                homing_failed = true;
                                if motion_aborted() {
                                    // Interrupted on purpose (M410/M112): not an end-stop failure
                                    hwa::warn!("[task_stepper] Homing aborted");
                                } else {
                                    hwa::error!("[task_stepper] Homing failed. Raising SYS_ALARM");
                                    event_bus
                                        .publish_event(EventStatus::containing(EventFlags::SYS_ALARM))
                                        .await;
                                }
                                }
                            }
                        }
                    }
                } else {
                    hwa::debug!("dry_run: Skipping homing");
                }
                if homing_failed {
                    park(&motion_planner).await;
                    steppers_off = true;
                    // The position is unknown: the homing moved the axes (stopped, or its end-stop
                    // never found), or it never could (not ready)
                    if !position_kept {
                        motion_planner.motion_status().invalidate_position();
                    }
                } else {
                    // Right after homing, the logical position is where the homing ended (the safe
                    // homing point, Z at the clearance above the bed plane, or the end-stops of the
                    // axes homed alone) plus the home offsets (M206)
                    let status = motion_planner.motion_status();
                    let parks = plan.park.is_some();
                    let plan = hwa::controllers::HomingPlan { end: homed_native, ..plan };
                    let position = motion_planner
                        .homing_end_position(&status.get_current_position(), &plan);
                    // The park is planned behind the homing already, from where it was expected to
                    // end: the last planned position is the park's. Its start deviation (the
                    // rounding of the motors) is corrected as the one of any segment
                    if !parks {
                        status.update_last_planned_position(_order_num, &position);
                    }
                    status.update_current_position(_order_num, &position);
                    status.set_homed_axes(plan.homed);
                    // Some axes are still unknown (e.g. `G28 X Y` before Z is homed)
                    if !plan.position_known() {
                        status.set_position_unknown();
                    }
                }

                let consumed = motion_planner.consume_current_plan(&event_bus).await;
                hwa::debug!("Homing done");
                consumed
            }
        };
        hwa::trace!("Moves left: {}", consumed.moves_left);
        // The tool actions requested right after the consumed entry
        if !consumed.tools.is_empty() {
            let _delivered = deliver_tools(&event_bus, consumed.tools, consumed.order_num, steppers_off).await;
            // Only the delivered ones: the mode follows the one of the step executor
            #[cfg(feature = "with-fan-layer")]
            if let (true, Some(dynamic)) = (_delivered, consumed.tools.fan_layer_dynamic) {
                fan_dynamic = dynamic.is_on();
            }
        }
    }
}

/// Releases the extruder lead of the pressure advance when the motion stops (see
/// [motion::PressureAdvance::release]): an extruder-only window queued after the motion, so that
/// the extruder is at its nominal position while stopped. Not on abort (M410/M112), nor with the
/// steppers parked, nor with the motion broadcast (a window without a position): the lead is then
/// kept, and built at the start of the next move
#[cfg(feature = "with-pressure-advance")]
async fn release_pressure(
    pressure_advance: &mut motion::PressureAdvance,
    event_bus: &hwa::types::EventBus,
    order_num: u32,
    steppers_off: bool,
) {
    if cfg!(feature = "with-motion-broadcast")
        || steppers_off
        || motion_aborted()
        || !pressure_advance.is_leading()
    {
        return;
    }
    let Some((multi_timer, forward)) = pressure_advance.release(
        STEPPER_PLANNER_MICROSEGMENT_PERIOD_US,
        STEPPER_PLANNER_CLOCK_PERIOD_US,
    ) else {
        return;
    };
    // Virtual motion (dry run, no step actuator): only the state is updated
    if HAS_STEP_ACTUATOR && !event_bus.has_flags(EventFlags::DRY_RUN).await {
        STEP_DRIVER
            .push(
                order_num,
                #[cfg(feature = "with-motion-broadcast")]
                hwa::MotionDelta::new(),
                multi_timer,
                CoordSel::E,
                match forward {
                    true => CoordSel::E,
                    false => CoordSel::empty(),
                },
                None,
                #[cfg(feature = "with-fan-layer")]
                0,
            )
            .await;
        // Not part of the next segment (whose steps are checked by its own)
        #[cfg(feature = "assert-motion")]
        let _ = STEP_DRIVER.flush().await;
    }
}

/// Completes the shaped motion of X and Y when the commanded motion stops (see
/// [motion::InputShaper::flush_window]): windows of the shaped axes queued after the motion, the
/// last one ending exactly at the commanded steps. Virtual motion (dry run, no step actuator): the
/// state only. On abort (M410/M112) the motors stop where they are (see [abort_shaping])
#[cfg(feature = "with-input-shaping")]
async fn flush_shaping(
    input_shaper: &mut motion::InputShaper,
    motion_planner: &hwa::controllers::MotionPlanner,
    event_bus: &hwa::types::EventBus,
    order_num: u32,
    steppers_off: bool,
) {
    if input_shaper.is_at_rest() {
        return;
    }
    let virtual_motion = !HAS_STEP_ACTUATOR || event_bus.has_flags(EventFlags::DRY_RUN).await;
    loop {
        if steppers_off || motion_aborted() {
            abort_shaping(input_shaper, motion_planner);
            return;
        }
        let Some((multi_timer, dir_fwd)) =
            input_shaper.flush_window(STEPPER_PLANNER_MICROSEGMENT_PERIOD_US)
        else {
            break;
        };
        if !virtual_motion {
            STEP_DRIVER
                .push(
                    order_num,
                    multi_timer,
                    CoordSel::X | CoordSel::Y,
                    dir_fwd,
                    None,
                    #[cfg(feature = "with-fan-layer")]
                    0,
                )
                .await;
        }
    }
    // At rest: the tool actions queued from now on are where the head is
    STEP_DRIVER.set_tool_delay_us(0);
    // Not part of the next segment (whose steps are checked by its own)
    #[cfg(feature = "assert-motion")]
    if !virtual_motion {
        let _ = STEP_DRIVER.flush().await;
    }
}

/// Stops the shaped motion where the motors are (abort, alarm): the current position is corrected
/// by what they lag the commanded one, so that it stays the real one
#[cfg(feature = "with-input-shaping")]
fn abort_shaping(input_shaper: &mut motion::InputShaper, motion_planner: &hwa::controllers::MotionPlanner) {
    STEP_DRIVER.set_tool_delay_us(0);
    let lag = input_shaper.abort();
    if lag == [0, 0] {
        return;
    }
    hwa::debug!("[task_stepper] Shaped motion interrupted. Lag (steps): {:?}", lag);
    let steps_per_su = motion_planner.motion_config().get_steps_per_space_unit_as_vector();
    let status = motion_planner.motion_status();
    let mut position = status.get_current_position();
    let mut space = position.space_pos;
    for (k, axis) in motion::SHAPED_AXES.iter().enumerate() {
        if let (Some(p), Some(spu)) = (space.get_coord(*axis), steps_per_su.get_coord(*axis)) {
            if spu.is_defined_positive() {
                space.set_coord(*axis, Some(p + Real::from_lit(lag[k] as i64, 0) / spu));
            }
        }
    }
    position.update_from_space_coordinates(&space.rdp(6));
    status.update_current_position(0, &position);
}

/// Hands the tool actions requested right after an executed entry to the step executor: they
/// are applied right after the step windows already queued (those of the entry), and right
/// before the windows of the next motion, which is not delayed (see
/// [hwa::controllers::StepPlan::marker]). Applied at once when nothing moves (the steppers are
/// parked: the step executor is idle and its ticker paused) or the motion is virtual (dry run, no
/// step actuator), and discarded with the motion on abort (M410/M112) or alarm. Returns whether
/// they were delivered (not discarded).
async fn deliver_tools(
    event_bus: &hwa::types::EventBus,
    tools: hwa::controllers::ToolActions,
    order_num: u32,
    steppers_off: bool,
) -> bool {
    if motion_aborted() || event_bus.has_flags(EventFlags::SYS_ALARM).await {
        hwa::debug!("[task_stepper] order_num:{:?} Tool actions discarded", order_num);
        return false;
    }
    let dry_run = event_bus.has_flags(EventFlags::DRY_RUN).await;
    let tools = if dry_run { tools.for_dry_run() } else { tools };
    if steppers_off || dry_run || !HAS_STEP_ACTUATOR {
        STEP_DRIVER.apply_tools_now(&tools);
    } else {
        STEP_DRIVER.push_tools(order_num, tools).await;
    }
    true
}

/// The tool outputs the step executor switches: the PWM of the fans and the laser (shared with
/// their controllers)
async fn tool_outputs(
    _motion_planner: &hwa::controllers::MotionPlanner,
) -> hwa::controllers::ToolOutputs {
    #[allow(unused)]
    let driver = _motion_planner.motion_driver().lock().await;
    hwa::controllers::ToolOutputs::new(
        #[cfg(feature = "with-fan-layer")]
        (*driver.fan_layer_controller.lock().await).clone(),
        #[cfg(feature = "with-fan-extra-1")]
        (*driver.fan_extra_1_controller.lock().await).clone(),
        #[cfg(feature = "with-laser-or-spindle")]
        (*driver._laser_controller.lock().await).clone(),
        #[cfg(feature = "with-coolant")]
        (*driver.coolant_controller.lock().await).clone(),
    )
}

/// Waits until the machine is ready for motion ([crate::helpers::MOTION_READY_FLAGS]: power on,
/// drivers configured), for [crate::helpers::MOTION_READY_TIMEOUT_MS] at most. Normally immediate:
/// the commands are only planned when ready. Fails in alarm mode, and on timeout (e.g. the power
/// went off with moves queued): then the alarm is raised (the queued moves are discarded) and the
/// position is lost (homing is required). Never waits forever.
async fn wait_motion_ready<M: hwa::AsyncRawMutex>(
    subscriber: &mut hwa::EventBusSubscriber<'static, M>,
    event_bus: &hwa::types::EventBus,
    motion_planner: &hwa::controllers::MotionPlanner,
) -> bool {
    match embassy_time::with_timeout(
        Duration::from_millis(crate::helpers::MOTION_READY_TIMEOUT_MS),
        subscriber.ft_wait_for(EventStatus::containing(crate::helpers::MOTION_READY_FLAGS)),
    )
    .await
    {
        Ok(Ok(())) => true,
        // SYS_ALARM: the queued moves are being discarded
        Ok(Err(())) => false,
        Err(_) => {
            hwa::error!(
                "[task_stepper] Not ready for motion (power / TMC drivers): {:?}. Raising SYS_ALARM",
                event_bus.get_status().await
            );
            motion_planner.motion_status().invalidate_position();
            event_bus
                .publish_event(EventStatus::containing(EventFlags::SYS_ALARM))
                .await;
            false
        }
    }
}

/// Test instrumentation of the native simulator: the planned junction speeds of the segments, as
/// the stepper executes them
#[cfg(all(test, feature = "native"))]
pub mod segment_trace {
    use std::sync::Mutex;

    /// A segment: order number, entry, exit and rest speeds (space units per second)
    #[derive(Clone, Copy, Debug)]
    pub struct Record {
        pub order_num: u32,
        pub v_enter: f64,
        pub v_exit: f64,
        pub v_rest: f64,
    }

    static LOG: Mutex<Option<std::vec::Vec<Record>>> = Mutex::new(None);

    /// Starts recording
    pub fn start() {
        *LOG.lock().unwrap() = Some(std::vec::Vec::new());
    }

    /// Stops recording and returns the segments executed since [start], in order
    pub fn stop() -> std::vec::Vec<Record> {
        LOG.lock().unwrap().take().unwrap_or_default()
    }

    pub(crate) fn record(segment: &crate::hwa::controllers::Segment, order_num: u32) {
        if let Some(log) = LOG.lock().unwrap().as_mut() {
            log.push(Record {
                order_num,
                v_enter: segment.speed_enter_su_s.to_f64(),
                v_exit: segment.speed_exit_su_s.to_f64(),
                #[cfg(feature = "with-motion-chaining")]
                v_rest: segment.speed_rest_su_s.to_f64(),
                #[cfg(not(feature = "with-motion-chaining"))]
                v_rest: 0.0,
            });
        }
    }
}

/// Request to abort the ongoing motion and discard the queued plans (M410/M112)
static MOTION_ABORT: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// Sets or clears the motion abort request.
///
/// While set, the ongoing segment is interrupted at the next micro-segment boundary (the real
/// position is kept consistent with the steps actually performed) and every queued plan is
/// discarded without being executed.
pub fn abort_motion(abort: bool) {
    if abort {
        // A load and a store: no read-modify-write atomics on the Cortex-M0+ (only the aborts,
        // in turn, write it)
        let aborts = ABORTS.load(core::sync::atomic::Ordering::Relaxed);
        ABORTS.store(aborts.wrapping_add(1), core::sync::atomic::Ordering::Release);
    }
    MOTION_ABORT.store(abort, core::sync::atomic::Ordering::Release);
}

/// The motion aborts so far (M410/M112). The abort request only lasts while the motion stops: a
/// command made of several motions (G29, G30) compares this count to know it was aborted meanwhile
static ABORTS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// The motion aborts so far (see [ABORTS])
pub fn aborts() -> u32 {
    ABORTS.load(core::sync::atomic::Ordering::Acquire)
}

/// Whether the motion was aborted since `aborts` (a count of [aborts()]) or an abort is in
/// progress: what a sequence of moves checks, as the request is cleared once the motion stopped
/// (a move suspended meanwhile, e.g. the probing of G29 while the stop runs, does not see it)
pub fn aborted_since(aborts: u32) -> bool {
    motion_aborted() || self::aborts() != aborts
}

/// The host channels: the first ones of [hwa::CommChannel], all but `Internal` and `Sink`
const HOST_CHANNELS: usize = <hwa::CommChannel as strum::EnumCount>::COUNT - 2;
const _: () = assert!(hwa::CommChannel::Internal as usize == HOST_CHANNELS);

/// The aborts counted when the command of each host channel began ([command_begins])
static COMMAND_ABORTS: [core::sync::atomic::AtomicU32; HOST_CHANNELS] =
    [const { core::sync::atomic::AtomicU32::new(0) }; HOST_CHANNELS];

/// The command of a host `channel` begins (each channel runs one at a time): its moves not queued
/// yet when the motion is aborted (M410, M112: a move waiting for a slot of a full queue, the
/// segments of an arc) are discarded, as Marlin's, instead of moving once the stop ends. Only the
/// host channels: the others are not only the commands' (the pieces of an arc, of a move split by
/// the bed mesh, are queued as `Internal`'s), see [moves_aborted]
pub fn command_begins(channel: hwa::CommChannel) {
    if let Some(begun) = COMMAND_ABORTS.get(channel as usize) {
        begun.store(aborts(), core::sync::atomic::Ordering::Release);
    }
}

/// The aborts counted when the command of a host `channel` began ([command_begins]); the current
/// count for the other channels. What a move built ahead keeps (`with-motion-core`): queued later
/// by the motion core, when the host may have begun its next command, it is discarded by an abort
/// since its own command began (see [moves_aborted])
pub fn command_aborts(channel: hwa::CommChannel) -> u32 {
    match COMMAND_ABORTS.get(channel as usize) {
        Some(begun) => begun.load(core::sync::atomic::Ordering::Acquire),
        None => aborts(),
    }
}

/// Whether the motion was aborted since the command of a host `channel` began, or an abort is in
/// progress (the other channels: only the latter)
pub fn command_aborted(channel: hwa::CommChannel) -> bool {
    match COMMAND_ABORTS.get(channel as usize) {
        Some(begun) => aborted_since(begun.load(core::sync::atomic::Ordering::Acquire)),
        None => motion_aborted(),
    }
}

/// Whether the moves of `channel` that began at `begun` (a count of [aborts()]: a move waiting for
/// a slot, the pieces of an arc) are discarded: the motion was aborted since, or since the command
/// of its host began
pub fn moves_aborted(channel: hwa::CommChannel, begun: u32) -> bool {
    aborted_since(begun) || command_aborted(channel)
}

/// Whether a motion abort (M410/M112) is in progress
#[inline]
pub fn motion_aborted() -> bool {
    MOTION_ABORT.load(core::sync::atomic::Ordering::Acquire)
}

async fn park(motion_planner: &hwa::controllers::MotionPlanner) {
    #[cfg(feature = "trace-commands")]
    hwa::info!("[trace-commands] [task_stepper] Stepping parked");
    STEP_DRIVER.flush().await;
    motion_planner
        .motion_driver()
        .lock()
        .await
        .step_actuator()
        .disable_steppers(CoordSel::all_axis());
    STEP_DRIVER.reset();
    hwa::controllers::motion_control::pause_ticker();
}

async fn unpark(motion_planner: &hwa::controllers::MotionPlanner, enable_steppers: bool) {
    hwa::controllers::motion_control::resume_ticker();
    if enable_steppers {
        STEP_DRIVER.flush().await;
        motion_planner
            .motion_driver()
            .lock()
            .await
            .step_actuator()
            .enable_steppers(CoordSel::all_axis());
        STEP_DRIVER.reset();
    }
    #[cfg(feature = "trace-commands")]
    hwa::info!("[trace-commands] [task_stepper] Stepping resumed");
}
