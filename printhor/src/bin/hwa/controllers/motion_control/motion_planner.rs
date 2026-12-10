//! Motion Planner
use crate::{hwa, motion, processing};
use hwa::Contract;
use hwa::HwiContract;
#[cfg(feature = "with-homing")]
use hwa::controllers::ExecPlan::Homing;
use hwa::math;

use hwa::controllers::motion_control::motion_ring_buffer::RingBuffer;
use hwa::controllers::{MovType, PlanEntry, ScheduledMove, motion_control};

/// The segment of a displacement, before it is queued (see `MotionPlanner::prepare_displacement`)
enum PreparedMove {
    /// A negligible displacement: nothing to move
    Nothing,
    Segment(motion_control::Segment),
}

/// A `G0`/`G1` built ahead, committed and not yet queued (see `MotionPlanner::build_move`)
pub struct BuiltMove {
    segment: motion_control::Segment,
    mnemonic: &'static str,
    action: hwa::DeferAction,
    /// The aborts counted when its command began: a stop (M410, M112) since then discards it, even
    /// when queued once its host began the next command (see `task_stepper::command_aborts`)
    begun: u32,
}
use hwa::{EventFlags, EventStatus, PersistentState};
use math::Real;

use math::TVector;

/// The execution plan action dequeued from the buffer
pub enum ExecPlan {
    Segment(motion_control::Segment, hwa::CommChannel, u32),
    Dwell(Option<u32>, hwa::CommChannel, u32),
    SetPosition(motion_control::Position, hwa::CommChannel, u32),
    #[cfg(feature = "with-homing")]
    Homing(hwa::CommChannel, u32, motion_control::HomingPlan),
    /// Tool actions queued alone (see [PlanEntry::Tools]): applied once consumed
    Tools(hwa::CommChannel, u32),
}

/// What [MotionPlanner::consume_current_plan] leaves to the executor of the plan
pub struct ConsumedPlan {
    /// The entries left in the queue
    pub moves_left: u8,
    /// Tool actions to apply right after the consumed entry (see
    /// [MotionPlanner::schedule_tool_action])
    pub tools: hwa::controllers::ToolActions,
    /// The order number of the consumed entry
    pub order_num: u32,
}

/// The `MotionPlanner` struct is responsible for handling the motion planning logic
/// within the system. It encompasses the mechanisms for buffering motion plans,
/// signaling motion states, and interacting with the associated motion driver.
///
/// # Fields
///
/// * `defer_channel` - A reference to the channel used for sending deferred events.
/// * `ring_buffer` - A `Mutex` guarding the ring buffer that stores motion plans.
/// * `move_planned` - Configuration state indicating whether a move is planned.
/// * `available` - Configuration state indicating availability for new motion plans.
/// * `motion_config` - Reference to the configuration settings for the motion control.
/// * `motion_st` - A `Mutex` guarding the motion status data.
/// * `motion_driver` - Reference to the driver responsible for executing motion commands.
pub struct MotionPlanner {
    /// The motion queue and its planning (reachable through `Deref`: `motion_planner.plan(..)`)
    queue: MotionQueue,
    motion_driver: hwa::types::MotionDriver,
    /// The step pins of the motion driver (a handle), reachable without waiting for the motion
    /// driver: see [MotionPlanner::step_actuator]
    step_actuator: hwa::controllers::StepActuatorController,
}

/// The motion queue and its planning: everything of the [MotionPlanner] but the hardware (the
/// motion driver and the step pins, only needed to home). The planner dereferences to it, so its
/// methods are called on the planner. Without hardware, it can be built on its own in the unit
/// tests (see `MotionQueue::new_detached`): G-code planned and executed as the firmware does
pub struct MotionQueue {
    // The channel to send deferred events
    pub defer_channel: hwa::types::DeferChannel,

    ring_buffer: hwa::types::MotionRingBuffer,
    move_planned: &'static PersistentState<hwa::types::MotionSignalMutexType, bool>,
    available: &'static PersistentState<hwa::types::MotionSignalMutexType, bool>,
    motion_config: hwa::controllers::MotionConfig,
    motion_status: hwa::controllers::MotionStatus,
}

impl core::ops::Deref for MotionPlanner {
    type Target = MotionQueue;

    fn deref(&self) -> &MotionQueue {
        &self.queue
    }
}

/// The path acceleration limit of a move (`M204`), Marlin's: the retract acceleration (`R`) for the
/// extruder-only moves (retractions and recoveries, `G10`/`G11` included), the print acceleration
/// (`P`) for the other extruding moves, the travel acceleration (`T`) otherwise. Without `R`, the
/// extruder-only moves take the print acceleration. `None`: only the per axis limits apply
fn move_accel_limit(
    is_extruding: bool,
    extruder_only: bool,
    print: Option<Real>,
    retract: Option<Real>,
    travel: Option<Real>,
) -> Option<Real> {
    match (is_extruding, extruder_only) {
        (true, true) => retract.or(print),
        (true, false) => print,
        (false, _) => travel,
    }
}

/// The speed of a move along `u_abs` (its unit vector, in absolute values) capped so that all its
/// motors together take `max_rate` steps per second at most ([HwiContract::MAX_STEP_RATE];
/// `steps_per_su`: the microsteps of each motor per space unit). `0`: no cap
fn step_rate_cap(speed: Real, u_abs: TVector<Real>, steps_per_su: TVector<Real>, max_rate: u32) -> Real {
    // The steps of all the motors per space unit along the move
    let steps = (u_abs * steps_per_su).sum();
    match max_rate > 0 && steps.is_defined_positive() {
        true => speed.min(Real::from_lit(max_rate as i64, 0) / steps),
        false => speed,
    }
}

/// Moves appended between two motion chainings. A chaining costs its window (the moves within
/// braking distance of the end of the plan), so chaining every few moves divides its cost per
/// move. The moves not chained yet keep their rest-to-rest plan, which is always valid; they are
/// chained right away when the queue gets short (see `schedule_raw_move`).
///
/// 4 moves, or a fifth of a long queue (at most 8): the throughput slowdown keeps the queue about
/// half full (see `motion::throughput_speed_cap`), so with a 40-move queue (SKR Mini E3) 8 still
/// leaves 12 chained moves of look-ahead, and the chaining costs ~27% less per move (host
/// op-count model of the pen-test circle, `motion/op_cost.rs`)
#[cfg(feature = "with-motion-chaining")]
const CHAIN_BATCH: u8 = {
    let b = Contract::SEGMENT_QUEUE_SIZE / 5;
    if b < 4 {
        4
    } else if b > 8 {
        8
    } else {
        b
    }
};

/// Max length of each linear segment approximating an arc (G2/G3) or a spline (G5), in world
/// units. Shorter segments are used where the chordal tolerance requires it
#[cfg(any(feature = "with-arcs", feature = "with-beziers"))]
const ARC_SEGMENT_LENGTH_WU: Real = math::ONE;
/// Upper bound of linear segments per arc or spline
#[cfg(any(feature = "with-arcs", feature = "with-beziers"))]
const ARC_MAX_SEGMENTS: i64 = 2048;
/// The chordal tolerance of the curves, of the board ([HwiContract::ARC_CHORD_TOLERANCE_STEPS]:
/// 0.2 step, 1 on the boards without FPU; `ARC_CHORD_TOLERANCE_STEPS` at build time), within the
/// bounds that keep the path near the curve and the segments countable
#[cfg(any(feature = "with-arcs", feature = "with-beziers"))]
const _: () = assert!(
    Contract::ARC_CHORD_TOLERANCE_STEPS > 0.0 && Contract::ARC_CHORD_TOLERANCE_STEPS <= 8.0,
    "ARC_CHORD_TOLERANCE_STEPS must be in (0, 8]"
);

impl MotionPlanner {
    /// This constructor sets up the `MotionPlanner` with provided references to the
    /// necessary components such as the `defer_channel`, `motion_config`, and `motion_driver`.
    /// It also initializes internal fields such as the motion plan ring buffer, motion status,
    /// and various configuration states.
    ///
    /// # Warning
    /// A motion planner can only be instantiated once
    ///
    /// # Arguments
    ///
    /// * `defer_channel` - A reference to the channel for sending deferred events.
    /// * `motion_config` - Reference to the configuration settings for motion control.
    /// * `motion_driver` - Reference to the driver responsible for executing motion commands.
    ///
    /// # Returns
    ///
    /// A new `MotionPlanner` instance with the specified configuration.
    ///
    /// # Explanation
    ///
    /// The `new` method is essential for creating a well-initialized `MotionPlanner` object that
    /// can handle motion planning tasks effectively. By setting up the `defer_channel`, `motion_config`,
    /// and `motion_driver`, the `MotionPlanner` is equipped with the necessary tools to manage motion commands
    /// and states. The initialization of the ring buffer and motion status ensures that the planner starts
    /// with a clean slate and is ready to process new motion plans.
    ///
    /// # Examples
    ///
    /// ```
    /// use crate::hwa::{DeferChannelRef, MotionConfigRef, MotionDriverRef, EventBusRef};
    /// use crate::MotionPlanner;
    ///
    /// // Assume defer_channel, motion_config, motion_driver, and event_bus are already defined
    /// let defer_channel: DeferChannelRef = /* initialize defer channel */;
    /// let motion_config: MotionConfigRef = /* initialize motion config */;
    /// let motion_driver: MotionDriverRef = /* initialize motion driver */;
    /// let event_bus: EventBusRef = /* initialize event bus */;
    ///
    /// let motion_planner = MotionPlanner::new(defer_channel, motion_config, motion_status, motion_driver, step_actuator);
    ///
    /// // To make the motion_planner ready, call the `start` method
    /// async {
    ///     motion_planner.start(&event_bus).await;
    /// };
    ///
    /// // Now the motion_planner is ready to be used
    /// ```
    pub fn new(
        defer_channel: hwa::types::DeferChannel,
        motion_config: hwa::controllers::MotionConfig,
        motion_status: hwa::controllers::MotionStatus,
        motion_driver: hwa::types::MotionDriver,
        step_actuator: hwa::controllers::StepActuatorController,
    ) -> Self {
        Self {
            queue: MotionQueue::new(defer_channel, motion_config, motion_status),
            motion_driver,
            step_actuator,
        }
    }

    pub fn motion_driver(&self) -> &hwa::types::MotionDriver {
        &self.motion_driver
    }

    /// The step pins (end-stops, enable, direction), the same as those of the motion driver,
    /// without waiting for it: the Trinamic task holds the motion driver during each configuration
    /// or check of the drivers (up to seconds while they do not answer). For the commands that only
    /// read the end-stops or switch the drivers off (`M119`, `M84`, the emergency stop). Each pin
    /// access takes the critical section of the actuator, as the step ticker does
    pub fn step_actuator(&self) -> &hwa::controllers::StepActuatorController {
        &self.step_actuator
    }

    /// Runs the homing. Returns the native (machine) position reached
    #[cfg(feature = "with-homing")]
    pub async fn do_homing(
        &self,
        order_num: u32,
        plan: &motion_control::HomingPlan,
        event_bus: &hwa::types::EventBus,
    ) -> Result<TVector<Real>, ()> {
        let _ = order_num;
        #[cfg(feature = "trace-commands")]
        hwa::info!("[trace-commands] Locking for homming");

        let result = self
            .motion_driver
            .lock()
            .await
            .homing_action(self.motion_config(), plan)
            .await;
        event_bus
            .publish_event(hwa::EventStatus::not_containing(hwa::EventFlags::HOMING))
            .await;
        result.map_err(|_| ())
    }
}

#[allow(unused)]
impl MotionQueue {
    /// The queue of the planner (see [MotionPlanner::new]): its ring buffer and signals are
    /// static (once per firmware)
    pub fn new(
        defer_channel: hwa::types::DeferChannel,
        motion_config: hwa::controllers::MotionConfig,
        motion_status: hwa::controllers::MotionStatus,
    ) -> Self {
        type PersistentStateType<M> = hwa::PersistentState<M, bool>;

        Self {
            defer_channel,
            motion_config,
            ring_buffer: hwa::make_static_async_controller!(
                "MotionRingBuffer",
                hwa::types::MotionRingBufferMutexStrategy,
                RingBuffer::new()
            ),
            move_planned: hwa::make_static_ref!(
                "MovePlannedSignal",
                PersistentStateType<hwa::types::MotionSignalMutexType>,
                PersistentState::new()
            ),
            available: hwa::make_static_ref!(
                "MoveAvailableSignal",
                PersistentStateType<hwa::types::MotionSignalMutexType>,
                PersistentState::new()
            ),
            motion_status,
        }
    }

    /// A queue of its own, for the unit tests: its ring buffer and signals are leaked instead of
    /// static, so that every test builds one (the firmware planner of the integration scenarios,
    /// in the same test binary, keeps its statics)
    #[cfg(test)]
    pub fn new_detached(
        defer_channel: hwa::types::DeferChannel,
        motion_config: hwa::controllers::MotionConfig,
        motion_status: hwa::controllers::MotionStatus,
    ) -> Self {
        use alloc::boxed::Box;
        let leak_signal = || -> &'static PersistentState<hwa::types::MotionSignalMutexType, bool> {
            Box::leak(Box::new(PersistentState::new()))
        };
        Self {
            defer_channel,
            motion_config,
            ring_buffer: hwa::StaticAsyncController::new(hwa::types::MotionRingBufferMutexStrategy::new(
                Box::leak(Box::new(hwa::AsyncMutex::new(RingBuffer::new()))),
            )),
            move_planned: leak_signal(),
            available: leak_signal(),
            motion_status,
        }
    }

    /// Starts the motion planner and publishes an event indicating that the motion queue is empty.
    ///
    /// This method resets the `move_planned` configuration, signals the `available` configuration,
    /// and publishes an event to the provided `event_bus` indicating that the movement queue is empty.
    ///
    /// # Arguments
    ///
    /// * `event_bus` - A reference to the event bus for publishing events.
    ///
    /// # Explanation
    ///
    /// This method is essential for initializing the motion planner's state and
    /// ensuring it starts from a clean slate. By resetting the `move_planned` configuration,
    /// the method ensures that any previous move plans are discarded,
    /// preventing unintended motions. The `available` configuration is set to `true` to
    /// signal that the motion planner is ready to accept new motion plans.
    ///
    /// Publishing an event indicating that the motion queue is empty is crucial for
    /// other components of the system to recognize that the motion planner is in an idle state
    /// and ready for new instructions. This helps in maintaining synchronization across
    /// different parts of the system and ensuring smooth operation.
    ///
    /// It is important to note that the motion planner will remain idle and not execute any movements until this `start` method is called.
    /// This ensures that no motion-related activities commence before the system is fully set up and ready, preventing any accidental or unplanned actions.
    pub async fn start(&self, event_bus: &hwa::types::EventBus) {
        self.move_planned.reset();
        self.available.signal(true);
        event_bus
            .publish_event(
                hwa::EventStatus::containing(EventFlags::MOV_QUEUE_EMPTY)
                    .and_not_containing(EventFlags::MOV_QUEUE_FULL),
            )
            .await;
    }

    // Dequeues actual velocity plan

    /// Dequeues the current velocity plan segment.
    ///
    /// This method is used to retrieve the current segment of the motion plan and its associated communication channel.
    /// It continuously checks the ring buffer for an available plan entry and processes it accordingly.
    /// If a `PlannedMove` is found, it returns the planned data and the communication channel.
    ///
    /// # Arguments
    ///
    /// * `event_bus` - A reference to the event bus for publishing events.
    ///
    /// # Returns
    ///
    /// An `Option` containing a tuple with the segment data and the communication channel.
    /// If no segment data is available, it returns `None`.
    ///
    /// # Explanation
    ///
    /// This method plays a crucial role in the motion planning process as it dequeues the current segment of
    /// the velocity plan, which is essential for executing motion commands in a sequential manner.
    /// It ensures that the motion planner continually processes and executes planned movements, dwell commands,
    /// and homing commands by checking the ring buffer and handling different types of `PlanEntry`.
    /// If a `PlannedMove` entry is found, it marks it as `Executing` and returns the planned data and communication channel.
    ///
    /// In the case of a `Homing` entry, it publishes an event indicating that a homing operation is in progress.
    /// For dwell commands, it sets a flag to indicate that dwelling needs to be performed.
    ///
    /// The method ensures that the motion planner's state is correctly updated and synchronized with the event
    /// bus, which is important for maintaining the overall system's consistency and reliability.
    pub async fn next_plan(&self, event_bus: &hwa::types::EventBus) -> ExecPlan {
        loop {
            let _ = self.move_planned.wait().await;
            {
                let mut rb = self.ring_buffer.lock().await;
                let head = rb.head as usize;
                match rb.data[head] {
                    PlanEntry::Empty => {
                        self.move_planned.reset();
                    }
                    PlanEntry::Dwell(channel, sleep, _deferred, order_num) => {
                        rb.data[head] =
                            PlanEntry::Executing(MovType::Dwell(channel), true, order_num);
                        return ExecPlan::Dwell(sleep, channel, order_num);
                    }
                    PlanEntry::SetPosition(channel, position, _deferred, order_num) => {
                        rb.data[head] = PlanEntry::Executing(
                            MovType::SetPosition(channel),
                            _deferred,
                            order_num,
                        );
                        return ExecPlan::SetPosition(position, channel, order_num);
                    }
                    PlanEntry::PlannedMove(planned_data, action, channel, _deferred, order_num) => {
                        hwa::debug!(
                            "PlannedMove starting: {} / {} h={}",
                            rb.used,
                            Contract::SEGMENT_QUEUE_SIZE,
                            head
                        );
                        rb.data[head] = PlanEntry::Executing(
                            MovType::Move(action, channel),
                            _deferred,
                            order_num,
                        );
                        return ExecPlan::Segment(planned_data, channel, order_num);
                    }
                    #[cfg(feature = "with-homing")]
                    PlanEntry::Homing(channel, _deferred, order_num, plan) => {
                        event_bus
                            .publish_event(hwa::EventStatus::containing(hwa::EventFlags::HOMING))
                            .await;
                        rb.data[head] =
                            PlanEntry::Executing(MovType::Homing(channel), true, order_num);
                        return Homing(channel, order_num, plan);
                    }
                    PlanEntry::Tools(channel, order_num) => {
                        rb.data[head] =
                            PlanEntry::Executing(MovType::Tools(channel), false, order_num);
                        return ExecPlan::Tools(channel, order_num);
                    }
                    PlanEntry::Executing(_, _, _) => {
                        self.move_planned.reset();
                        hwa::error!("Unexpected error: RingBuffer Overrun");
                    }
                }
            }
        }
    }

    pub async fn num_queued(&self) -> u8 {
        let mut rb = self.ring_buffer.lock().await;
        rb.used
    }

    /// Runs `f` with the motion frozen and the motors parked (`M801`'s step interrupt benchmark,
    /// which owns the step ticker meanwhile): the move queue locked and empty, so that nothing is
    /// planned nor executed meanwhile, and the step ticker paused (the stepper task parks the
    /// motors, disabled, a few seconds after the last move). Waits up to `park_wait` for that.
    /// `None` when the motion did not stop in time
    #[cfg(feature = "mcu-bench")]
    pub async fn run_parked<R>(&self, park_wait: embassy_time::Duration, f: impl AsyncFnOnce() -> R) -> Option<R> {
        use hwa::controllers::motion_control::ticker_running;
        let deadline = embassy_time::Instant::now() + park_wait;
        loop {
            if !ticker_running() {
                let rb = self.ring_buffer.lock().await;
                if rb.used == 0 && !ticker_running() {
                    let result = f().await;
                    drop(rb);
                    return Some(result);
                }
            }
            if embassy_time::Instant::now() >= deadline {
                return None;
            }
            embassy_time::Timer::after_millis(100).await;
        }
    }

    /// Consumes the current segment data from the ring buffer.
    ///
    /// # Description
    ///
    /// This method is responsible for processing the current segment data that has been executed in the motion planner.
    /// It retrieves the current entry from the ring buffer and performs the necessary actions based on the type of movement.
    /// The method ensures the proper handling of homing, dwell, and move actions by publishing appropriate events
    /// and updating the system's state.
    ///
    /// # Arguments
    ///
    /// * `event_bus` - A reference to the event bus for publishing events.
    ///
    /// # Returns
    ///
    /// The remaining used slots in the ring buffer after consuming the current segment data, and
    /// the tool actions to apply right after it (taken together with the entry, so that none
    /// attached meanwhile is lost).
    ///
    /// # Usage
    ///
    /// This method is essential for the motion planning system to maintain synchronization between the executed movements
    /// and the event bus. It ensures that events such as homing completion and dwell completion are correctly published,
    /// and it also handles the deferment of actions if necessary.
    ///
    /// This function is typically called after the execution of a movement has been completed to update the state
    /// of the ring buffer and signal the availability of slots for new commands. It is an integral part of the system
    /// to ensure that the motion planner operates smoothly and consistently by managing the state of planned and executed movements.
    pub async fn consume_current_plan(&self, event_bus: &hwa::types::EventBus) -> ConsumedPlan {
        let mut rb = self.ring_buffer.lock().await;
        let head = rb.head;
        hwa::debug!("Movement completed @rq[{}] (ongoing={})", head, rb.used.saturating_sub(1));
        let tools = core::mem::take(&mut rb.post_tools[head as usize]);
        let order_num = match &rb.data[head as usize] {
            PlanEntry::Executing(_, _, order_num) => *order_num,
            _ => 0,
        };
        match &rb.data[head as usize] {
            #[cfg(feature = "with-homing")]
            PlanEntry::Executing(MovType::Homing(channel), _is_defer, order_num) => {
                event_bus
                    .publish_event(hwa::EventStatus::not_containing(hwa::EventFlags::HOMING))
                    .await;
                if *_is_defer {
                    self.defer_channel
                        .send(hwa::DeferEvent::Completed(
                            hwa::DeferAction::Homing,
                            *channel,
                            *order_num,
                        ))
                        .await;
                }
            }
            PlanEntry::Executing(MovType::Dwell(channel), _is_defer, order_num) => {
                if *_is_defer {
                    self.defer_channel
                        .send(hwa::DeferEvent::Completed(
                            hwa::DeferAction::Dwell,
                            *channel,
                            *order_num,
                        ))
                        .await;
                }
            }
            PlanEntry::Executing(MovType::SetPosition(channel), _is_defer, order_num) => {
                if *_is_defer {
                    self.defer_channel
                        .send(hwa::DeferEvent::Completed(
                            hwa::DeferAction::SetPosition,
                            *channel,
                            *order_num,
                        ))
                        .await;
                }
            }
            PlanEntry::Executing(MovType::Move(action, channel), _is_defer, order_num) => {
                if *_is_defer {
                    self.defer_channel
                        .send(hwa::DeferEvent::Completed(*action, *channel, *order_num))
                        .await;
                }
            }
            // Never deferred: answered when queued
            PlanEntry::Executing(MovType::Tools(_), _, _) => {}
            _ => {
                hwa::error!("consume_current_plan: unexpected PlanEntry at head={}", head);
            }
        }
        rb.data[head as usize] = PlanEntry::Empty;
        rb.head = match head + 1 < Contract::SEGMENT_QUEUE_SIZE as u8 {
            true => head + 1,
            false => 0u8,
        };
        rb.used -= 1;
        // A slot is free: the issuer that filled the queue may send more
        if let Some((action, channel, order_num)) = rb.slot_waiter.take() {
            self.defer_channel
                .send(hwa::DeferEvent::Completed(action, channel, order_num))
                .await;
        }
        // Moves still waiting for a batched chaining (end of the input): chained before the
        // stepper reaches them
        #[cfg(feature = "with-motion-chaining")]
        if rb.unchained > 0 && rb.used <= CHAIN_BATCH + 2 {
            self.chain(&mut rb);
        }
        hwa::debug!("- used={}, h={} ", rb.used, head);
        let mut queue_status_event = EventStatus::not_containing(EventFlags::MOV_QUEUE_FULL);
        event_bus
            .publish_event(match rb.used == 0 {
                true => queue_status_event.and_containing(EventFlags::MOV_QUEUE_EMPTY),
                false => queue_status_event,
            })
            .await;
        self.available.signal(true);
        ConsumedPlan {
            moves_left: rb.used,
            tools,
            order_num,
        }
    }

    /// Queues tool actions (`M106`/`M107`, `M3`-`M5`, `M7`-`M9`) at the end of the motion queue:
    /// they take effect right after the motion queued so far and right before the motion queued
    /// after them, or right away when nothing is queued nor moving.
    ///
    /// They are attached to the newest entry of the queue (see `RingBuffer::post_tools`) instead
    /// of taking a slot: the look-ahead is not shortened and the motion chaining is not broken
    /// (the junction between the moves before and after them keeps its speed). So they are never
    /// delayed by a full queue either. Only an empty queue takes a slot, with a [PlanEntry::Tools]
    /// entry, as the executor still has to apply them after the steps already queued in the step
    /// executor. Once the entry is executed, the stepper task hands them to the step executor,
    /// which applies them between the last step window of the entry and the first one of the next
    /// motion, without delaying it (see [hwa::controllers::StepPlan::marker]).
    ///
    /// Answered at once ([processing::CodeExecutionSuccess::QUEUED]), as a move.
    pub async fn schedule_tool_action(
        &self,
        channel: hwa::CommChannel,
        actions: hwa::controllers::ToolActions,
        event_bus: &hwa::types::EventBus,
        order_num: u32,
    ) -> Result<processing::CodeExecutionSuccess, processing::CodeExecutionFailure> {
        if actions.is_empty() {
            return Ok(processing::CodeExecutionSuccess::OK);
        }
        let mut rb = self.ring_buffer.lock().await;
        if rb.used > 0 {
            // After the newest entry, whatever it is: a move (even being executed), a dwell, a
            // homing...
            let newest = rb
                .index_from_tail(1)
                .map_err(|_| processing::CodeExecutionFailure::ERR)?;
            rb.post_tools[newest as usize].merge(&actions);
            hwa::debug!("Tool actions queued after @rq[{}]", newest);
        } else {
            // An empty queue always has room
            let insert = rb
                .index_from_tail(0)
                .map_err(|_| processing::CodeExecutionFailure::ERR)?;
            rb.data[insert as usize] = PlanEntry::Tools(channel, order_num);
            rb.post_tools[insert as usize] = actions;
            rb.used += 1;
            hwa::debug!("Tool actions queued alone @rq[{}]", insert);
            event_bus
                .publish_event(hwa::EventStatus::not_containing(
                    hwa::EventFlags::MOV_QUEUE_EMPTY,
                ))
                .await;
            self.move_planned.signal(true);
        }
        Ok(processing::CodeExecutionSuccess::QUEUED)
    }

    /// Schedules a raw movement operation for the motion planner.
    ///
    /// # Description
    ///
    /// This method is responsible for scheduling a raw movement action. It processes the given movement type and enqueues it in the
    /// motion planner's ring buffer. This ensures the motion planner operates sequentially, managing the movement commands
    /// based on their arrival and execution status.
    ///
    /// Scheduling a raw move involves:
    /// - Checking availability in the ring buffer to enqueue new commands.
    /// - Locking the ring buffer to ensure thread safety during enqueue operations.
    /// - Possibly deferring the action if the ring buffer is full.
    /// - Publishing events to notify other subsystems about the execution status and results.
    ///
    /// # Usage
    ///
    /// This method is commonly used in scenarios where precise control over the motion actions is required. The operations are:
    /// - Scheduling homing actions for system calibration.
    /// - Adding delay (dwell) operations between movements.
    /// - Enqueuing move actions to control hardware actuators like motors and servos.
    ///
    /// The method is executed asynchronously to ensure non-blocking operations, allowing the motion planner to handle other tasks
    /// concurrently. After enqueuing the new command, it signals availability in the ring buffer, coordinating subsequent operations
    /// and maintaining smooth motion control.
    ///
    /// # Arguments
    ///
    /// * `channel` - The communication channel through which the motion planner receives commands.
    /// * `action` - The deferred action (if any) that specifies the type of move.
    /// * `move_type` - The type of movement to be scheduled (e.g., raw move, homing, dwell).
    /// * `blocking` - A boolean indicating whether the operation should block until completion.
    /// * `event_bus` - A reference to the event bus for publishing events.
    ///
    /// # Returns
    ///
    /// A `Result` indicating the success or failure of the code execution. On success, it provides `CodeExecutionSuccess`; on failure,
    /// it returns `CodeExecutionFailure`.
    ///
    /// # Example
    ///
    /// ```rust
    /// let result = planner.schedule_raw_move(channel, action, move_type, blocking, event_bus).await;
    /// match result {
    ///     Ok(success) => println!("Move scheduled successfully: {:?}", success),
    ///     Err(failure) => eprintln!("Failed to schedule move: {:?}", failure),
    /// }
    /// ```
    ///
    async fn schedule_raw_move(
        &self,
        _mnemonic: &'static str,
        channel: hwa::CommChannel,
        action: hwa::DeferAction,
        move_type: ScheduledMove,
        blocking: bool,
        event_bus: &hwa::types::EventBus,
        num_order: u32,
        line_tag: Option<u32>,
    ) -> Result<processing::CodeExecutionSuccess, processing::CodeExecutionFailure> {
        hwa::debug!("schedule_raw_move() BEGIN");
        // A move built ahead advanced the last planned position already (see `build_move`)
        let position_committed = matches!(move_type, ScheduledMove::BuiltMove(..));
        // The aborts so far: a stop while it waits for a slot discards it. A move built ahead: those
        // when its command began, a stop since then discards it (it was built, and answered, before)
        let begun = match &move_type {
            ScheduledMove::BuiltMove(_, _, begun) => *begun,
            _ => crate::tasks::task_stepper::aborts(),
        };
        loop {
            self.available.wait().await;
            {
                let mut rb = self.ring_buffer.lock().await;
                // A stop (M410, M112) while it waited for a slot (which the stop freed), or since
                // the command of its host began: the move is discarded, not queued. It was built
                // from the planned position before the stop, which sets it where the motion stopped
                if crate::tasks::task_stepper::moves_aborted(channel, begun) {
                    hwa::debug!("schedule_raw_move() discarded: the motion was aborted");
                    return Ok(processing::CodeExecutionSuccess::OK);
                }
                // Metrics: time with the ring buffer locked (the stepper can not take a segment)
                let _t_plan = super::motion_metrics::now_us();
                #[allow(unused_mut)]
                let mut _chain_us: u64 = 0;
                // The command that fills the queue: a blocking issuer (a print job) simply waits in
                // this loop for a free slot with its next one. A non-blocking issuer (a host over a
                // serial port) must not send more while the queue is full: it is answered as soon
                // as a slot is freed (see `RingBuffer::slot_waiter`). If it finds the queue full
                // anyway, it waits in this loop as well (never rejected). Answering it only when that
                // (newest) move was executed, as before, drained the whole queue: the motion ran
                // out of look-ahead every SEGMENT_QUEUE_SIZE moves (a stop on a curve)
                let fills_queue = rb.used == Contract::SEGMENT_QUEUE_SIZE - 1;
                // Answered when executed (homing, dwell)
                let mut is_defer = false;

                if rb.used < Contract::SEGMENT_QUEUE_SIZE {
                    #[cfg(feature = "with-motion-chaining")]
                    let mut do_adjust = false;

                    // `used` < size, so the tail is always valid: the error is not expected
                    let curr_insert_index = match rb.index_from_tail(0) {
                        Ok(index) => index,
                        Err(_) => return Err(processing::CodeExecutionFailure::ERR),
                    };

                    let (curr_planned_entry, event) = match move_type {
                        ScheduledMove::Move(curr_segment_in, _order_num)
                        | ScheduledMove::BuiltMove(curr_segment_in, _order_num, ..) => {
                            // Created at rest with zero boundary accelerations: the chaining
                            // (closed-form model) needs nothing else from it
                            #[allow(unused_mut)]
                            let mut curr_segment = curr_segment_in;

                            // Throughput slowdown (see `motion::throughput_speed_cap`)
                            #[cfg(feature = "with-motion-chaining")]
                            {
                                rb.sample_move_period(
                                    embassy_time::Instant::now().as_micros() as u32,
                                    CHAIN_BATCH,
                                );
                                let period_s = Real::from_lit(rb.move_period_us as i64, 0)
                                    * Real::from_f32(1.0e-6);
                                let d = curr_segment.displacement_su;
                                let mut v = motion::throughput_speed_cap(
                                    d,
                                    curr_segment.speed_target_su_s,
                                    rb.used,
                                    Contract::SEGMENT_QUEUE_SIZE,
                                    period_s,
                                    &mut rb.slowdown_credit_s,
                                );
                                // Along a run of short moves (those the slowdown may affect: they
                                // last less than 1.5 production times at their target speed), the
                                // move rate rises by at most 2% per move; it may drop at once (the
                                // queue is emptying). The production time goes up when the motion
                                // is faster (the stepper task takes more CPU per second), which
                                // made the speed oscillate between the slowed down and the target
                                // speed. The rate, not the speed: the throughput bounds the moves
                                // per second, and a move slowed down for being much shorter (its
                                // speed is proportional to its length) held the next ones at its
                                // speed, rising 2% per move (a crawl of tens of moves, through a
                                // retraction, a Z hop and a travel)
                                let short = d < curr_segment.speed_target_su_s
                                    * period_s
                                    * Real::from_f32(1.5);
                                if short && rb.slowdown_rate > math::ZERO {
                                    v = v.min(d * rb.slowdown_rate * Real::from_f32(1.02));
                                }
                                rb.slowdown_rate = match short
                                    && v < curr_segment.speed_target_su_s
                                    && d > math::ZERO
                                {
                                    true => v / d,
                                    false => math::ZERO,
                                };
                                // TMPTRACE
                                hwa::debug!(
                                    "TMPTRACE P t={} n={} T={} v0={} v={}",
                                    embassy_time::Instant::now().as_micros() as u32,
                                    rb.used,
                                    rb.move_period_us,
                                    (curr_segment.speed_target_su_s * Real::from_f32(10.0)).int(),
                                    (v * Real::from_f32(10.0)).int()
                                );
                                if v < curr_segment.speed_target_su_s {
                                    curr_segment.cap_speed(v);
                                    super::motion_metrics::record_slowdown();
                                }
                                super::motion_metrics::record_move_period(rb.move_period_us);
                            }

                            if let Ok(prev_index) = rb.index_from_tail(1) {
                                match &mut rb.data[prev_index as usize] {
                                    PlanEntry::PlannedMove(prev_segment, _, _, _, _) => {
                                        #[cfg(feature = "with-motion-chaining")]
                                        {
                                            let proj: Real =
                                                prev_segment.unit_vector_dir.scalar_projection(
                                                    curr_segment.unit_vector_dir,
                                                );
                                            // Always recorded: a reversal (proj <= 0) caps the
                                            // junction to zero when the chaining runs over it.
                                            // Further limited by the velocity jump the corner
                                            // causes (see `motion::corner_speed_factor`)
                                            curr_segment.proj_prev = motion::corner_speed_factor(
                                                proj,
                                                prev_segment
                                                    .speed_target_su_s
                                                    .min(curr_segment.speed_target_su_s),
                                                self.motion_config.get_corner_speed_change(),
                                            );
                                            if proj.is_defined_positive() {
                                                hwa::debug!(
                                                    "RingBuffer [{:?}, {:?}] chained: ({:?}) proj ({:?}) = ({:?})",
                                                    prev_index,
                                                    curr_insert_index,
                                                    prev_segment.unit_vector_dir,
                                                    curr_segment.unit_vector_dir,
                                                    proj
                                                );
                                                #[cfg(feature = "with-motion-chaining")]
                                                hwa::debug!(
                                                    "\ts : vi = [{:?} < {:?}] - vtarget = {:?} - vo = [{:?} < {:?}]:",
                                                    prev_segment.speed_enter_su_s,
                                                    prev_segment.speed_enter_constrained_su_s,
                                                    prev_segment.speed_target_su_s,
                                                    prev_segment.speed_exit_su_s,
                                                    prev_segment.speed_exit_constrained_su_s,
                                                );
                                                hwa::debug!("\t\tproj = {:?}", proj);
                                                do_adjust = true;
                                                prev_segment.proj_next = proj;
                                            }
                                        }
                                    }
                                    _ => {}
                                }
                            }

                            #[cfg(feature = "debug-motion")]
                            hwa::info!(
                                "[MotionPlanner] order_num:{:?} L:{:?} MotionPlan queued. space src: [{:#?}], dest: [{:#?}], vmax: [ {:?}, [{:?}] ]",
                                _order_num,
                                line_tag.unwrap_or(0),
                                curr_segment.src_pos,
                                curr_segment.dest_pos,
                                curr_segment.speed_target_su_s,
                                curr_segment.unit_vector_dir.abs() * curr_segment.speed_target_su_s
                            );
                            if !position_committed {
                                let pos = hwa::controllers::Position::new_from(
                                    curr_segment.dest_world_pos,
                                    curr_segment.dest_pos,
                                );
                                self.motion_status
                                    .update_last_planned_position(_order_num, &pos);
                            }
                            (
                                PlanEntry::PlannedMove(
                                    curr_segment,
                                    action,
                                    channel,
                                    is_defer,
                                    _order_num,
                                ),
                                hwa::EventStatus::containing(EventFlags::empty()),
                            )
                        }
                        #[cfg(feature = "with-homing")]
                        ScheduledMove::Homing(order_num, plan) => {
                            is_defer = true;
                            // The position the moves queued after it start from
                            let pos = self.homing_end_position(
                                &self.motion_status.get_last_planned_position(),
                                &plan,
                            );
                            self.motion_status
                                .update_last_planned_position(order_num, &pos);
                            // The axes are homed once it is executed (the soft end-stops apply
                            // from then on, see the stepper task), not here: a virtual homing
                            // (s-plot) does not home them
                            if !plan.position_known() {
                                self.motion_status.set_position_unknown();
                            }
                            (
                                PlanEntry::Homing(channel, is_defer, order_num, plan),
                                hwa::EventStatus::not_containing(hwa::EventFlags::HOMING),
                            )
                        }
                        ScheduledMove::Dwell(sleep, order_num) => {
                            is_defer = true;
                            (
                                PlanEntry::Dwell(channel, sleep, is_defer, order_num),
                                hwa::EventStatus::containing(EventFlags::MOV_QUEUE_EMPTY),
                            )
                        }
                        ScheduledMove::SetPosition(position, _order_num) => {
                            is_defer = false;
                            self.motion_status
                                .update_last_planned_position(_order_num, &position);
                            (
                                PlanEntry::SetPosition(channel, position, is_defer, _order_num),
                                hwa::EventStatus::containing(EventFlags::empty()),
                            )
                        }
                    };

                    hwa::debug!(
                        "Mov queued @{} ({} / {})",
                        curr_insert_index,
                        rb.used + 1,
                        Contract::SEGMENT_QUEUE_SIZE
                    );

                    #[cfg(feature = "with-motion-chaining")]
                    let is_move = matches!(curr_planned_entry, PlanEntry::PlannedMove(..));
                    // A non-move entry is a chain boundary: the moves before it are chained now
                    #[cfg(feature = "with-motion-chaining")]
                    if !is_move {
                        rb.break_move_period();
                    }
                    #[cfg(feature = "with-motion-chaining")]
                    if !is_move && rb.unchained > 0 {
                        let t_chain = super::motion_metrics::now_us();
                        self.chain(&mut rb);
                        _chain_us = super::motion_metrics::now_us().saturating_sub(t_chain);
                    }
                    rb.data[curr_insert_index as usize] = curr_planned_entry;
                    rb.used += 1;
                    // Batched chaining: every CHAIN_BATCH appended moves (the cost of a chaining
                    // is that of its window, see `perform_motion_chaining_after_append`), or right
                    // away when the queue is short (the stepper is about to take them). Until then
                    // the newest moves keep their rest-to-rest plan (always valid and continuous).
                    #[cfg(feature = "with-motion-chaining")]
                    {
                        if do_adjust {
                            rb.unchained = rb.unchained.saturating_add(1);
                        }
                        if rb.unchained > 0
                            && (rb.unchained >= CHAIN_BATCH || rb.used <= CHAIN_BATCH + 2)
                        {
                            let t_chain = super::motion_metrics::now_us();
                            self.chain(&mut rb);
                            _chain_us += super::motion_metrics::now_us().saturating_sub(t_chain);
                        }
                    }
                    super::motion_metrics::record_plan(
                        super::motion_metrics::now_us().saturating_sub(_t_plan),
                        _chain_us,
                    );

                    event_bus
                        .publish_event(hwa::EventStatus::not_containing(
                            hwa::EventFlags::MOV_QUEUE_EMPTY,
                        ))
                        .await;
                    self.move_planned.signal(true);
                    let wait_slot = fills_queue && !blocking && !is_defer;
                    if wait_slot {
                        rb.slot_waiter = Some((action, channel, num_order));
                    }
                    // The issuer is answered when a slot is freed (or the entry executed): the
                    // interval to its next move is the pace of the motion, not a production time.
                    // Measured, it made the throughput slowdown follow the motion: with the queue
                    // full (a host streaming), every move took the duration of the moves executed
                    // meanwhile as its production time (~25 ms instead of a few), and the slowdown
                    // then made the motion slower still
                    #[cfg(feature = "with-motion-chaining")]
                    if wait_slot || is_defer {
                        rb.break_move_period();
                    }
                    return if is_defer || wait_slot {
                        // Shall wait for one de-allocation in order to enqueue more
                        hwa::debug!("schedule_raw_move() - Finally deferred");
                        #[cfg(feature = "trace-commands")]
                        hwa::info!(
                            "[trace-commands] Promised {} #order: {} line: {:?}",
                            _mnemonic,
                            num_order,
                            line_tag
                        );
                        self.defer_channel
                            .send(hwa::DeferEvent::AwaitRequested(action, channel, num_order))
                            .await;
                        Ok(processing::CodeExecutionSuccess::DEFERRED(event))
                    } else {
                        #[cfg(feature = "trace-commands")]
                        hwa::info!(
                            "[trace-commands] Commited #order: {} #line: {:?}",
                            num_order,
                            line_tag
                        );
                        hwa::debug!("schedule_raw_move() END - Finally queued");
                        Ok(processing::CodeExecutionSuccess::QUEUED)
                    };
                } else {
                    super::motion_metrics::record_queue_full_wait();
                    #[cfg(feature = "with-motion-chaining")]
                    rb.break_move_period();
                    self.available.reset();
                    event_bus
                        .publish_event(EventStatus::containing(EventFlags::MOV_QUEUE_FULL))
                        .await;
                    // Never rejected: the issuer waits here for a free slot, so its answer is
                    // deferred until the move is queued (and further, through `slot_waiter`, if it
                    // fills the queue again). A non-blocking issuer only gets here when the queue
                    // was filled by someone else (a print job, the inner segments of an arc or a
                    // bezier, another channel) or when the host does not wait for the `ok`:
                    // rejecting it with BUSY forced the host to resend it
                    hwa::debug!(
                        "schedule_raw_move() queue full: {} / {} h={}. Waiting for a slot",
                        rb.used,
                        Contract::SEGMENT_QUEUE_SIZE,
                        rb.head
                    );
                }
            }
        }
    }

    /// Chains the newest moves (see [motion::perform_motion_chaining_after_append]) and clears
    /// the pending count.
    ///
    /// The stepper corrects the position deviation (a rounding residual of whole steps, at most
    /// ~½ step per axis) by re-deriving each displacement before executing it. One full step per
    /// axis bounds that change with a 2x margin; the planner keeps every blend feasible within it.
    #[cfg(feature = "with-motion-chaining")]
    fn chain(&self, rb: &mut embassy_sync::mutex::MutexGuard<'_, <Contract as HwiContract>::MotionRingBufferMutexType, RingBuffer>) {
        let displacement_tolerance = self
            .motion_config
            .get_steps_per_space_unit_as_vector()
            .map_values(|_, steps| match steps > math::ZERO {
                true => Some(steps.recip()),
                false => None,
            })
            .norm2()
            .unwrap_or(math::ZERO);
        let _ = motion::perform_motion_chaining_after_append(rb, displacement_tolerance);
        rb.unchained = 0;
    }

    pub fn motion_config(&self) -> &hwa::controllers::MotionConfig {
        &self.motion_config
    }

    pub fn motion_status(&self) -> &hwa::controllers::MotionStatus {
        &self.motion_status
    }

    /// Plans and schedules a series of motion commands based on the given GCode.
    ///
    /// Depending on the provided GCode, this method performs different motion planning
    /// and scheduling actions. It supports G0 (rapid move), G1 (linear move), G4 (dwell),
    /// G28 (homing), G29 (leveling), G29_1, and G29_2 commands. Any unsupported GCodes
    /// will yield an error.
    ///
    /// # Parameters
    /// - `channel`: The communication channel to be used for issuing commands.
    /// - `gc`: The GCode command that needs to be processed.
    /// - `blocking`: A boolean indicating if the command should block until completion.
    /// - `event_bus`: A reference to the event bus for publishing events.
    ///
    /// # Returns
    /// A `Result` which is:
    /// - `Ok` if the command was successfully planned and scheduled.
    /// - `Err` if the command was not yet implemented or other execution failures occurred.
    ///
    /// # Usage
    /// This method is integral to motion control systems where precise planning and
    /// execution of motion commands are required. It ensures that various types of
    /// motion commands from GCode are handled correctly and appropriately scheduled
    /// to execute in an asynchronous manner. This helps in maintaining smooth and
    /// coordinated movements for CNC machines or 3D printers.
    pub async fn plan(
        &self,
        channel: hwa::CommChannel,
        gc: &processing::GCodeCmd,
        blocking: bool,
        event_bus: &hwa::types::EventBus,
    ) -> Result<processing::CodeExecutionSuccess, processing::CodeExecutionFailure> {
        match &gc.value {
            processing::GCodeValue::G0(t) => Ok(self
                .schedule_move(
                    "G0",
                    channel,
                    hwa::DeferAction::RapidMove,
                    t.into(),
                    t.f,
                    None,
                    blocking,
                    event_bus,
                    gc.order_num,
                    gc.line_tag,
                )
                .await?),
            processing::GCodeValue::G1(t) => Ok(self
                .schedule_move(
                    "G1",
                    channel,
                    hwa::DeferAction::LinearMove,
                    t.as_vector(),
                    t.f,
                    None,
                    blocking,
                    event_bus,
                    gc.order_num,
                    gc.line_tag,
                )
                .await?),
            #[cfg(feature = "with-beziers")]
            processing::GCodeValue::G5(bz) => Ok(self
                .schedule_bezier(channel, bz, event_bus, gc.order_num, gc.line_tag)
                .await?),
            #[cfg(feature = "with-arcs")]
            processing::GCodeValue::G2(arc) => Ok(self
                .schedule_arc("G2", channel, arc, true, event_bus, gc.order_num, gc.line_tag)
                .await?),
            #[cfg(feature = "with-arcs")]
            processing::GCodeValue::G3(arc) => Ok(self
                .schedule_arc("G3", channel, arc, false, event_bus, gc.order_num, gc.line_tag)
                .await?),
            processing::GCodeValue::G4(t) => {
                // G4 S<seconds> / G4 P<milliseconds>
                let millis = match (t.p, t.s) {
                    (Some(p), _) => Some(p.int().max(0) as u32),
                    (None, Some(s)) => Some((s * Real::from_lit(1000, 0)).int().max(0) as u32),
                    (None, None) => None,
                };
                Ok(self
                    .schedule_raw_move(
                        "G4",
                        channel,
                        hwa::DeferAction::Dwell,
                        ScheduledMove::Dwell(millis, gc.order_num),
                        blocking,
                        event_bus,
                        gc.order_num,
                        gc.line_tag,
                    )
                    .await?)
            }
            #[cfg(feature = "with-firmware-retraction")]
            processing::GCodeValue::G10 => Ok(self
                .schedule_retraction(channel, true, blocking, event_bus, gc.order_num, gc.line_tag)
                .await?),
            #[cfg(feature = "with-firmware-retraction")]
            processing::GCodeValue::G11 => Ok(self
                .schedule_retraction(channel, false, blocking, event_bus, gc.order_num, gc.line_tag)
                .await?),
            processing::GCodeValue::M400 => {
                // A zero-length dwell is always deferred and only completes when every previously
                // queued move has been executed, which is exactly the M400 semantics.
                Ok(self
                    .schedule_raw_move(
                        "M400",
                        channel,
                        hwa::DeferAction::Dwell,
                        ScheduledMove::Dwell(Some(0), gc.order_num),
                        blocking,
                        event_bus,
                        gc.order_num,
                        gc.line_tag,
                    )
                    .await?)
            }
                        #[cfg(all(feature = "with-motion", feature = "with-homing"))]
            processing::GCodeValue::G28(_x) => {
                // The axes given (with or without a value, as Marlin): none means all of them
                let requested = TVector::<Real>::from(_x.into()).not_nan_coords();
                let plan = self
                    .plan_homing(requested)
                    .ok_or(processing::CodeExecutionFailure::HomingRequired)?;
                event_bus
                    .publish_event(hwa::EventStatus::containing(hwa::EventFlags::HOMING))
                    .await;
                let homing = self
                    .schedule_raw_move(
                        "G28",
                        channel,
                        hwa::DeferAction::Homing,
                        ScheduledMove::Homing(gc.order_num, plan),
                        blocking,
                        event_bus,
                        gc.order_num,
                        gc.line_tag,
                    )
                    .await?;
                // The park right behind it (discarded with it when the homing fails: SYS_ALARM, or
                // a stop). G28 is answered when the homing ends: what comes next is queued after
                // the park (M400 waits for it, M114 reports it)
                if let Some(park) = plan.park {
                    let park = self.motion_config.logical_from_native(&park);
                    self.plan_park(channel, &park, event_bus, gc.order_num, gc.line_tag).await?;
                }
                Ok(homing)
            }
            processing::GCodeValue::G92(t) => {
                let new_coords: TVector<Real> = TVector::from(t.into());
                #[cfg(feature = "with-e-axis")]
                if let Some(e) = new_coords.get_coord(hwa::CoordSel::E) {
                    // The logical extruder position is a planning-time state
                    self.motion_status.set_logical_e(e);
                }
                let mut position = self.motion_status.get_last_planned_position();
                position.update_from_world_coordinates(&new_coords);
                Ok(self
                    .schedule_raw_move(
                        "G92",
                        channel,
                        hwa::DeferAction::SetPosition,
                        ScheduledMove::SetPosition(position, gc.order_num),
                        blocking,
                        event_bus,
                        gc.order_num,
                        gc.line_tag,
                    )
                    .await?)
            }
            processing::GCodeValue::G29 => Ok(processing::CodeExecutionSuccess::OK),
            processing::GCodeValue::G29_1 => Ok(processing::CodeExecutionSuccess::OK),
            processing::GCodeValue::G29_2 => Ok(processing::CodeExecutionSuccess::OK),
            _ => Err(processing::CodeExecutionFailure::NotYetImplemented),
        }
    }

    /// Converts a `F` word (world units per minute, as in standard GCode) to world units per
    /// second and updates the modal feed rate. Returns the feed rate to apply to the move.
    fn update_feed_rate(&self, f_wu_min: Option<Real>) -> Option<Real> {
        if let Some(f) = f_wu_min {
            if f.is_defined_positive() {
                self.motion_status
                    .set_feed_rate(f / Real::from_lit(60, 0));
            }
        }
        self.motion_status.get_feed_rate()
    }

    /// A rapid move (as `G0`) to `p1_wu` (the coordinates given, in the current G90/G91 mode), at
    /// `speed_wu_s` (world units/s) when given, else at the modal feed rate (the last `F`, the
    /// default travel speed before any). The modal feed rate is not changed. Without building a
    /// G-code: lighter for internal moves (e.g. the raise and the travel of `G30`)
    pub async fn plan_rapid_move(
        &self,
        channel: hwa::CommChannel,
        p1_wu: TVector<Real>,
        speed_wu_s: Option<Real>,
        event_bus: &hwa::types::EventBus,
        order_num: u32,
        line: Option<u32>,
    ) -> Result<processing::CodeExecutionSuccess, processing::CodeExecutionFailure> {
        self.schedule_move(
            "G0",
            channel,
            hwa::DeferAction::RapidMove,
            p1_wu,
            None,
            speed_wu_s,
            true,
            event_bus,
            order_num,
            line,
        )
        .await
    }

    /// Plans a linear move (G0/G1) to `p1_wu`, interpreted according to the positioning modes
    /// (G90/G91 and M82/M83). `f_wu_min` is the (optional) `F` word in world units per minute
    /// (modal). `speed_wu_s` (world units/s), when given, is the speed of this move instead,
    /// leaving the modal feed rate untouched (internal moves)
    async fn schedule_move(
        &self,
        mnemonic: &'static str,
        channel: hwa::CommChannel,
        action: hwa::DeferAction,
        p1_wu: TVector<Real>,
        f_wu_min: Option<Real>,
        speed_wu_s: Option<Real>,
        blocking: bool,
        event_bus: &hwa::types::EventBus,
        order_num: u32,
        line: Option<u32>,
    ) -> Result<processing::CodeExecutionSuccess, processing::CodeExecutionFailure> {
        #[cfg(feature = "with-mesh-leveling")]
        if let Some(result) = self
            .schedule_leveled_move(
                mnemonic, channel, action, p1_wu, f_wu_min, speed_wu_s, blocking, event_bus, order_num, line,
            )
            .await
        {
            return result;
        }
        let (prepared, _e_target) =
            self.prepare_move(mnemonic, action, p1_wu, f_wu_min, speed_wu_s, order_num, line)?;
        let result = match prepared {
            PreparedMove::Nothing => Ok(processing::CodeExecutionSuccess::OK),
            PreparedMove::Segment(segment) => {
                self.schedule_raw_move(
                    mnemonic,
                    channel,
                    action,
                    ScheduledMove::Move(segment, order_num),
                    blocking,
                    event_bus,
                    order_num,
                    line,
                )
                .await
            }
        };
        #[cfg(feature = "with-e-axis")]
        if let (Ok(_), Some(e)) = (&result, _e_target) {
            self.motion_status.set_logical_e(e);
        }
        result
    }

    /// The segment of a linear move (see [Self::schedule_move]) without queueing it, and the
    /// logical extruder position it leaves (when it has an `E` word). Updates the modal feed rate
    fn prepare_move(
        &self,
        mnemonic: &'static str,
        action: hwa::DeferAction,
        p1_wu: TVector<Real>,
        f_wu_min: Option<Real>,
        speed_wu_s: Option<Real>,
        order_num: u32,
        line: Option<u32>,
    ) -> Result<(PreparedMove, Option<Real>), processing::CodeExecutionFailure> {
        let p0_pos = self.motion_status.get_last_planned_position();
        if !p0_pos.is_set {
            return Err(processing::CodeExecutionFailure::HomingRequired);
        }
        let feed_rate = match speed_wu_s {
            Some(speed) => Some(speed),
            None => self.update_feed_rate(f_wu_min),
        };

        let target_wu = self.motion_target(&p0_pos, p1_wu);
        let (e_delta, e_target) = self.extruder_target(p1_wu);
        let prepared = self.prepare_displacement(
            mnemonic, action, &p0_pos, &target_wu, e_delta, feed_rate, true, order_num, line,
        )?;
        Ok((prepared, e_target))
    }

    /// The motion axes of a `G0`/`G1` to `p1_wu` from `p0_pos`, absolute (in the current G90/G91
    /// mode): only the coordinates given. E is handled apart (see [Self::extruder_target]): it is
    /// not a kinematic coordinate
    fn motion_target(&self, p0_pos: &hwa::controllers::Position, p1_wu: TVector<Real>) -> TVector<Real> {
        let p1_axis = p1_wu.selecting(hwa::CoordSel::motion_relevant_axis());
        if self.motion_status.is_absolute_positioning() {
            p1_axis
        } else {
            (p0_pos.world_pos + p1_axis).selecting(p1_axis.not_nan_coords())
        }
    }

    /// The E word of a move as a displacement from the logical extruder position, and the logical
    /// position it leaves (when given, in the current M82/M83 mode)
    fn extruder_target(&self, p1_wu: TVector<Real>) -> (Real, Option<Real>) {
        #[cfg(feature = "with-e-axis")]
        if let Some(e) = p1_wu.get_coord(hwa::CoordSel::E) {
            let logical_e = self.motion_status.get_logical_e();
            let target = match self.motion_status.is_e_relative() {
                true => logical_e + e,
                false => e,
            };
            return (target - logical_e, Some(target));
        }
        let _ = p1_wu;
        (math::ZERO, None)
    }

    /// A `G0`/`G1` over a bed that is not a plane, with the bed leveling: split where the straight
    /// line of the motors would leave the mesh (see [motion_control::bed_mesh::BedMesh::splits]),
    /// as the arcs, the pieces as internal moves (the issuer gets the response of the last one), the
    /// extrusion shared by their length. `None`: not needed (planned as any move)
    #[cfg(feature = "with-mesh-leveling")]
    async fn schedule_leveled_move(
        &self,
        mnemonic: &'static str,
        channel: hwa::CommChannel,
        action: hwa::DeferAction,
        p1_wu: TVector<Real>,
        f_wu_min: Option<Real>,
        speed_wu_s: Option<Real>,
        blocking: bool,
        event_bus: &hwa::types::EventBus,
        order_num: u32,
        line: Option<u32>,
    ) -> Option<Result<processing::CodeExecutionSuccess, processing::CodeExecutionFailure>> {
        let p0_pos = self.motion_status.get_last_planned_position();
        if !p0_pos.is_set || !motion_control::bed_mesh::is_active() {
            return None;
        }
        let mut end = p0_pos.world_pos;
        end.assign_if_set(
            hwa::CoordSel::motion_relevant_axis(),
            &self.clip_to_travel(&self.motion_target(&p0_pos, p1_wu)),
        );
        let xy = |p: &TVector<Real>| -> Option<[Real; 2]> {
            Some([p.get_coord(hwa::CoordSel::X)?, p.get_coord(hwa::CoordSel::Y)?])
        };
        let splits = motion_control::bed_mesh::splits(xy(&p0_pos.world_pos)?, xy(&end)?);
        if splits.is_empty() {
            return None;
        }
        let feed_rate = match speed_wu_s {
            Some(speed) => Some(speed),
            None => self.update_feed_rate(f_wu_min),
        };
        let (e_delta, _e_target) = self.extruder_target(p1_wu);
        let start = p0_pos.world_pos.selecting(hwa::CoordSel::motion_relevant_axis());
        let end = end.selecting(hwa::CoordSel::motion_relevant_axis());
        let mut result = Ok(processing::CodeExecutionSuccess::OK);
        let mut done = math::ZERO;
        let begun = crate::tasks::task_stepper::aborts();
        for t in splits.iter().copied().chain(core::iter::once(math::ONE)) {
            // A stop (M410, M112) meanwhile: the rest of the move is discarded (its pieces are
            // queued as `Internal`'s: see `task_stepper::moves_aborted`)
            if crate::tasks::task_stepper::moves_aborted(channel, begun) {
                break;
            }
            let last = t >= math::ONE;
            let target = match last {
                true => end,
                false => start + (end - start) * t,
            };
            let p_from = self.motion_status.get_last_planned_position();
            result = self
                .schedule_displacement(
                    mnemonic,
                    if last { channel } else { hwa::CommChannel::Internal },
                    action,
                    &p_from,
                    &target,
                    e_delta * (t - done),
                    feed_rate,
                    true,
                    // The pieces before the last must wait for room in the queue
                    blocking || !last,
                    event_bus,
                    order_num,
                    line,
                )
                .await;
            if result.is_err() {
                break;
            }
            done = t;
        }
        #[cfg(feature = "with-e-axis")]
        if let (Ok(_), Some(e)) = (&result, _e_target) {
            self.motion_status.set_logical_e(e);
        }
        Some(result)
    }

    /// Builds the segment of a `G0`/`G1` without queueing it (`with-motion-core`: on the main core,
    /// while the motion core queues the previous one, see `tasks::task_motion_core`). The move is
    /// committed: the last planned position and the logical extruder position advance to its end
    /// now, so that the next move is built from there. `None`: nothing to move.
    /// [Self::schedule_built_move] queues it.
    pub fn build_move(
        &self,
        channel: hwa::CommChannel,
        gc: &processing::GCodeCmd,
    ) -> Result<Option<BuiltMove>, processing::CodeExecutionFailure> {
        let begun = crate::tasks::task_stepper::command_aborts(channel);
        let (mnemonic, action, p1_wu, f_wu_min): (&'static str, hwa::DeferAction, TVector<Real>, Option<Real>) =
            match &gc.value {
                processing::GCodeValue::G0(t) => ("G0", hwa::DeferAction::RapidMove, t.into(), t.f),
                processing::GCodeValue::G1(t) => ("G1", hwa::DeferAction::LinearMove, t.as_vector(), t.f),
                _ => return Err(processing::CodeExecutionFailure::NotYetImplemented),
            };
        let (prepared, _e_target) =
            self.prepare_move(mnemonic, action, p1_wu, f_wu_min, None, gc.order_num, gc.line_tag)?;
        #[cfg(feature = "with-e-axis")]
        if let Some(e) = _e_target {
            self.motion_status.set_logical_e(e);
        }
        match prepared {
            PreparedMove::Nothing => Ok(None),
            PreparedMove::Segment(segment) => {
                self.motion_status.update_last_planned_position(
                    gc.order_num,
                    &hwa::controllers::Position::new_from(segment.dest_world_pos, segment.dest_pos),
                );
                Ok(Some(BuiltMove { segment, mnemonic, action, begun }))
            }
        }
    }

    /// Queues a move built by [Self::build_move] (on the motion core): the throughput slowdown,
    /// the corner projections and the look-ahead chaining, as any move
    pub async fn schedule_built_move(
        &self,
        channel: hwa::CommChannel,
        built: BuiltMove,
        blocking: bool,
        event_bus: &hwa::types::EventBus,
        order_num: u32,
        line: Option<u32>,
    ) -> Result<processing::CodeExecutionSuccess, processing::CodeExecutionFailure> {
        self.schedule_raw_move(
            built.mnemonic,
            channel,
            built.action,
            ScheduledMove::BuiltMove(built.segment, order_num, built.begun),
            blocking,
            event_bus,
            order_num,
            line,
        )
        .await
    }

    /// Plans a firmware retraction (G10) or recover (G11) according to M207/M208 settings. The
    /// recover gives back what the retraction took (its length and Z lift, as Marlin), plus the
    /// recover extra of M208. A retraction while retracted (or a recover while not) does nothing.
    ///
    /// Retraction does not alter the logical extruder position.
    #[cfg(feature = "with-firmware-retraction")]
    async fn schedule_retraction(
        &self,
        channel: hwa::CommChannel,
        retract: bool,
        blocking: bool,
        event_bus: &hwa::types::EventBus,
        order_num: u32,
        line: Option<u32>,
    ) -> Result<processing::CodeExecutionSuccess, processing::CodeExecutionFailure> {
        let retracted = self.motion_status.get_retracted();
        if retracted.is_some() == retract {
            // Already in the requested state
            return Ok(processing::CodeExecutionSuccess::OK);
        }
        let p0_pos = self.motion_status.get_last_planned_position();
        if !p0_pos.is_set {
            return Err(processing::CodeExecutionFailure::HomingRequired);
        }
        let cfg = self.motion_config.get_retraction();
        let (e_delta, feed_rate, z_hop, state) = match retracted {
            None => (
                -cfg.length,
                cfg.feed_rate,
                cfg.z_hop,
                Some(motion_control::Retracted {
                    length: cfg.length,
                    z_hop: cfg.z_hop,
                }),
            ),
            Some(r) => (r.length + cfg.recover_extra, cfg.recover_feed_rate, -r.z_hop, None),
        };
        #[allow(unused_mut)]
        let mut target_wu = TVector::new();
        #[cfg(feature = "with-z-axis")]
        if !z_hop.is_zero() {
            target_wu.set_coord(
                hwa::CoordSel::Z,
                p0_pos
                    .world_pos
                    .get_coord(hwa::CoordSel::Z)
                    .map(|z| z + z_hop),
            );
        }
        let _ = z_hop;
        let result = self
            .schedule_displacement(
                if retract { "G10" } else { "G11" },
                channel,
                hwa::DeferAction::LinearMove,
                &p0_pos,
                &target_wu,
                e_delta,
                Some(feed_rate),
                false,
                blocking,
                event_bus,
                order_num,
                line,
            )
            .await;
        if result.is_ok() {
            self.motion_status.set_retracted(state);
        }
        result
    }

    /// Max distance (world units) between a curve and the segments approximating it:
    /// [HwiContract::ARC_CHORD_TOLERANCE_STEPS] of the smallest XY step, according to the current
    /// steps per unit
    #[cfg(any(feature = "with-arcs", feature = "with-beziers"))]
    fn chord_tolerance(&self) -> Real {
        let spm = self.motion_config.get_steps_per_space_unit_as_vector();
        let finest = Real::vmax(
            spm.get_coord(hwa::CoordSel::X),
            spm.get_coord(hwa::CoordSel::Y),
        );
        match finest {
            Some(f) if f.is_defined_positive() => Real::from_f32(Contract::ARC_CHORD_TOLERANCE_STEPS) / f,
            // Unknown resolution: the steps of a typical machine (80 steps per unit)
            _ => Real::from_f32(Contract::ARC_CHORD_TOLERANCE_STEPS / 80.0),
        }
    }

    /// Plans an arc (G2 clockwise / G3 counter-clockwise) in the selected plane (G17 XY, G18 ZX,
    /// G19 YZ, see [motion_control::Plane]): a helix when the coordinate of the axis normal to the
    /// plane is given. Approximated by linear segments of at most [ARC_SEGMENT_LENGTH_WU] world
    /// units, shortened as needed so that the path stays within the chordal tolerance
    /// ([MotionPlanner::chord_tolerance]).
    ///
    /// Intermediate segments are scheduled as internal blocking moves, so that the issuer only
    /// gets a single response, corresponding to the last segment.
    #[cfg(feature = "with-arcs")]
    async fn schedule_arc(
        &self,
        mnemonic: &'static str,
        channel: hwa::CommChannel,
        arc: &processing::ARC,
        clockwise: bool,
        event_bus: &hwa::types::EventBus,
        order_num: u32,
        line: Option<u32>,
    ) -> Result<processing::CodeExecutionSuccess, processing::CodeExecutionFailure> {
        use hwa::CoordSel;
        let p0_pos = self.motion_status.get_last_planned_position();
        if !p0_pos.is_set {
            return Err(processing::CodeExecutionFailure::HomingRequired);
        }
        let feed_rate = self.update_feed_rate(arc.coords.f);
        let absolute = self.motion_status.is_absolute_positioning();
        let plane = self.motion_status.get_plane();
        // The first and second axes of the plane, and the normal one (the linear axis of a helix)
        let (first, second, normal) = plane.axes();
        // The coordinate word of an axis (only those of the machine exist)
        let word = |_axis: CoordSel| -> Option<Real> {
            #[cfg(feature = "with-x-axis")]
            if _axis == CoordSel::X {
                return arc.coords.x;
            }
            #[cfg(feature = "with-y-axis")]
            if _axis == CoordSel::Y {
                return arc.coords.y;
            }
            #[cfg(feature = "with-z-axis")]
            if _axis == CoordSel::Z {
                return arc.coords.z;
            }
            None
        };

        let start = p0_pos.world_pos;
        let origin = |axis: CoordSel| start.get_coord(axis).unwrap_or(math::ZERO);
        let resolve = |axis: CoordSel| -> Real {
            match word(axis) {
                Some(v) if absolute => v,
                Some(v) => origin(axis) + v,
                None => origin(axis),
            }
        };
        let p0 = (origin(first), origin(second));
        let p1 = (resolve(first), resolve(second));
        let (n0, n1) = (origin(normal), resolve(normal));

        let geometry = match motion_control::ArcGeometry::new(
            p0,
            p1,
            plane.offsets(arc.i, arc.j, arc.k),
            arc.r,
            clockwise,
        ) {
            Ok(g) => g,
            Err(_why) => {
                hwa::error!("[MotionPlanner] {} ({}): {}", mnemonic, plane.code(), _why);
                return Err(processing::CodeExecutionFailure::ERR);
            }
        };
        let radius = geometry.radius;

        let arc_length = geometry.length();
        // Chordal tolerance: a chord of length c has a sagitta R - √(R² - c²/4) <= tol for
        // c <= 2·√(2·R·tol - tol²). Taking c as the arc length of each segment is conservative
        // (the arc is longer than its chord)
        let tol = self.chord_tolerance();
        let max_len = if tol >= radius {
            ARC_SEGMENT_LENGTH_WU
        } else {
            let c = math::TWO
                * (math::TWO * radius * tol - tol * tol)
                    .sqrt()
                    .unwrap_or(ARC_SEGMENT_LENGTH_WU);
            if c < ARC_SEGMENT_LENGTH_WU { c } else { ARC_SEGMENT_LENGTH_WU }
        };
        let num_segments = (arc_length / max_len)
            .ceil()
            .int()
            .clamp(1, ARC_MAX_SEGMENTS);

        #[cfg(feature = "with-e-axis")]
        let (e_delta_total, e_target) = match arc.coords.e {
            Some(e) => {
                let logical_e = self.motion_status.get_logical_e();
                let target = match self.motion_status.is_e_relative() {
                    true => logical_e + e,
                    false => e,
                };
                (target - logical_e, Some(target))
            }
            None => (math::ZERO, None),
        };
        #[cfg(not(feature = "with-e-axis"))]
        let e_delta_total = math::ZERO;

        let n = Real::from_lit(num_segments, 0);
        let mut result = Ok(processing::CodeExecutionSuccess::OK);
        let begun = crate::tasks::task_stepper::aborts();
        for segment in 1..=num_segments {
            // A stop (M410, M112) meanwhile: the rest of the arc is discarded (its segments are
            // queued as `Internal`'s: see `task_stepper::moves_aborted`)
            if crate::tasks::task_stepper::moves_aborted(channel, begun) {
                break;
            }
            let last = segment == num_segments;
            let fraction = Real::from_lit(segment, 0) / n;
            let (a, b) = if last { p1 } else { geometry.point(fraction) };
            let mut target_wu = TVector::new()
                .with_coord(first, Some(a))
                .with_coord(second, Some(b));
            // A helix: the normal axis moves linearly along the arc
            if word(normal).is_some() {
                target_wu.set_coord(normal, Some(n0 + (n1 - n0) * fraction));
            }
            let p_from = self.motion_status.get_last_planned_position();
            result = self
                .schedule_displacement(
                    mnemonic,
                    if last { channel } else { hwa::CommChannel::Internal },
                    hwa::DeferAction::LinearMove,
                    &p_from,
                    &target_wu,
                    e_delta_total / n,
                    feed_rate,
                    true,
                    // Intermediate segments must wait for room in the queue
                    true,
                    event_bus,
                    order_num,
                    line,
                )
                .await;
            if result.is_err() {
                break;
            }
        }
        #[cfg(feature = "with-e-axis")]
        if let (Ok(_), Some(e)) = (&result, e_target) {
            self.motion_status.set_logical_e(e);
        }
        result
    }

    /// Plans a cubic Bézier spline (G5) in the XY plane, from the current position to `X`/`Y`,
    /// with control points `start + (I, J)` and `end + (P, Q)`. Z and E (when given) are
    /// interpolated linearly with the curve parameter.
    ///
    /// The curve is approximated by linear segments of at most ~[ARC_SEGMENT_LENGTH_WU] world
    /// units (the length is bounded by the control polygon), shortened as needed so that the
    /// path stays within the chordal tolerance ([MotionPlanner::chord_tolerance]). As for arcs, intermediate
    /// segments are internal blocking moves: the issuer only gets the response of the last one.
    #[cfg(feature = "with-beziers")]
    async fn schedule_bezier(
        &self,
        channel: hwa::CommChannel,
        bz: &processing::BEZIER,
        event_bus: &hwa::types::EventBus,
        order_num: u32,
        line: Option<u32>,
    ) -> Result<processing::CodeExecutionSuccess, processing::CodeExecutionFailure> {
        use hwa::CoordSel;
        const MNEMONIC: &str = "G5";
        let p0_pos = self.motion_status.get_last_planned_position();
        if !p0_pos.is_set {
            return Err(processing::CodeExecutionFailure::HomingRequired);
        }
        if bz.i.is_none() && bz.j.is_none() || bz.p.is_none() && bz.q.is_none() {
            hwa::error!("[MotionPlanner] G5: missing I/J or P/Q");
            return Err(processing::CodeExecutionFailure::ERR);
        }
        // The control points are in XY: only with G17 (as LinuxCNC)
        if self.motion_status.get_plane() != motion_control::Plane::XY {
            hwa::error!("[MotionPlanner] G5: only in the XY plane (G17)");
            return Err(processing::CodeExecutionFailure::ERR);
        }
        let feed_rate = self.update_feed_rate(bz.coords.f);
        let absolute = self.motion_status.is_absolute_positioning();

        let start = p0_pos.world_pos;
        let x0 = start.get_coord(CoordSel::X).unwrap_or(math::ZERO);
        let y0 = start.get_coord(CoordSel::Y).unwrap_or(math::ZERO);
        let resolve = |value: Option<Real>, origin: Real| -> Real {
            match value {
                Some(v) if absolute => v,
                Some(v) => origin + v,
                None => origin,
            }
        };
        let x3 = resolve(bz.coords.x, x0);
        let y3 = resolve(bz.coords.y, y0);
        let x1 = x0 + bz.i.unwrap_or(math::ZERO);
        let y1 = y0 + bz.j.unwrap_or(math::ZERO);
        let x2 = x3 + bz.p.unwrap_or(math::ZERO);
        let y2 = y3 + bz.q.unwrap_or(math::ZERO);
        #[cfg(feature = "with-z-axis")]
        let z0 = start.get_coord(CoordSel::Z).unwrap_or(math::ZERO);
        #[cfg(feature = "with-z-axis")]
        let z1 = resolve(bz.coords.z, z0);

        // The control polygon length is an upper bound of the curve length
        let dist = |ax: Real, ay: Real, bx: Real, by: Real| {
            let (dx, dy) = (bx - ax, by - ay);
            (dx * dx + dy * dy).sqrt().unwrap_or(math::ZERO)
        };
        let polygon = dist(x0, y0, x1, y1) + dist(x1, y1, x2, y2) + dist(x2, y2, x3, y3);
        // Chordal tolerance. The polyline through n uniform parameter steps deviates at most
        // max|B''| / (8·n²) from the curve, and |B''| <= 6·max(|P0-2P1+P2|, |P1-2P2+P3|) = 6·M,
        // so n >= √(3·M / (4·tol)) keeps the deviation within tol
        let tol = self.chord_tolerance();
        let m = dist(math::ZERO, math::ZERO, x0 - math::TWO * x1 + x2, y0 - math::TWO * y1 + y2)
            .max(dist(math::ZERO, math::ZERO, x1 - math::TWO * x2 + x3, y1 - math::TWO * y2 + y3));
        let by_tolerance = (math::THREE * m / (math::FOUR * tol))
            .sqrt()
            .unwrap_or(math::ZERO)
            .ceil()
            .int();
        let by_length = (polygon / ARC_SEGMENT_LENGTH_WU).ceil().int();
        let num_segments = by_tolerance.max(by_length).clamp(1, ARC_MAX_SEGMENTS);

        #[cfg(feature = "with-e-axis")]
        let (e_delta_total, e_target) = match bz.coords.e {
            Some(e) => {
                let logical_e = self.motion_status.get_logical_e();
                let target = match self.motion_status.is_e_relative() {
                    true => logical_e + e,
                    false => e,
                };
                (target - logical_e, Some(target))
            }
            None => (math::ZERO, None),
        };
        #[cfg(not(feature = "with-e-axis"))]
        let e_delta_total = math::ZERO;

        let n = Real::from_lit(num_segments, 0);
        let mut result = Ok(processing::CodeExecutionSuccess::OK);
        let begun = crate::tasks::task_stepper::aborts();
        for segment in 1..=num_segments {
            // A stop (M410, M112) meanwhile: the rest of the curve is discarded (its segments are
            // queued as `Internal`'s: see `task_stepper::moves_aborted`)
            if crate::tasks::task_stepper::moves_aborted(channel, begun) {
                break;
            }
            let last = segment == num_segments;
            let t = Real::from_lit(segment, 0) / n;
            let (x, y) = if last {
                (x3, y3)
            } else {
                // B(t) = (1-t)³·P0 + 3(1-t)²t·P1 + 3(1-t)t²·P2 + t³·P3
                let u = math::ONE - t;
                let b0 = u * u * u;
                let b1 = math::THREE * u * u * t;
                let b2 = math::THREE * u * t * t;
                let b3 = t * t * t;
                (
                    b0 * x0 + b1 * x1 + b2 * x2 + b3 * x3,
                    b0 * y0 + b1 * y1 + b2 * y2 + b3 * y3,
                )
            };
            #[allow(unused_mut)]
            let mut target_wu = TVector::new()
                .with_coord(CoordSel::X, Some(x))
                .with_coord(CoordSel::Y, Some(y));
            #[cfg(feature = "with-z-axis")]
            if bz.coords.z.is_some() {
                target_wu.set_coord(CoordSel::Z, Some(z0 + (z1 - z0) * t));
            }
            let p_from = self.motion_status.get_last_planned_position();
            result = self
                .schedule_displacement(
                    MNEMONIC,
                    if last {
                        channel
                    } else {
                        hwa::CommChannel::Internal
                    },
                    hwa::DeferAction::LinearMove,
                    &p_from,
                    &target_wu,
                    e_delta_total / n,
                    feed_rate,
                    true,
                    // Intermediate segments must wait for room in the queue
                    true,
                    event_bus,
                    order_num,
                    line,
                )
                .await;
            if result.is_err() {
                break;
            }
        }
        #[cfg(feature = "with-e-axis")]
        if let (Ok(_), Some(e)) = (&result, e_target) {
            self.motion_status.set_logical_e(e);
        }
        result
    }

    /// Soft end-stops (Marlin's, M211): once homed, a target beyond the travel of an axis (see
    /// [hwa::controllers::MotionConfig::get_logical_travel], which follows the home offsets of
    /// M206) is clipped to it. Otherwise the axis would crash into its end-stop and lose steps:
    /// the position drifts and the next moves hit the end-stops again. Z is only clipped at the
    /// end of its travel (below the homing plane there is the bed, whose height depends on the
    /// probe). Only for kinematics whose world coordinates are those of the head.
    fn clip_to_travel(&self, target_wu: &TVector<Real>) -> TVector<Real> {
        #[allow(unused_mut)]
        let mut target = *target_wu;
        #[cfg(not(any(
            feature = "with-motion-anthropomorphic-kinematics",
            feature = "with-motion-delta-kinematics"
        )))]
        if self.motion_status.soft_endstops() && self.motion_status.is_homed() {
            let (min, max) = self.motion_config.get_logical_travel();
            target.apply_values(|coord, v| {
                let mut clipped = *v;
                // Z has no lower soft end-stop (probing, bed below the homing plane)
                #[cfg(feature = "with-z-axis")]
                let clip_low = coord != hwa::CoordSel::Z;
                #[cfg(not(feature = "with-z-axis"))]
                let clip_low = true;
                if clip_low {
                    if let Some(low) = min.get_coord(coord) {
                        clipped = clipped.max(low);
                    }
                }
                if let Some(high) = max.get_coord(coord) {
                    clipped = clipped.min(high);
                }
                #[cfg(feature = "debug-motion")]
                if clipped != *v {
                    hwa::info!("[MotionPlanner] {:?} clipped to the travel: {:?} -> {:?}", coord, v, clipped);
                }
                Some(clipped)
            });
        }
        target
    }

    /// Schedules the displacement from `p0_pos` to `target_wu` (only the set coordinates are
    /// considered) plus an extruder displacement of `e_delta` world units.
    ///
    /// `feed_rate_wu_s` applies to the path length of the motion axis, or to the extruder when
    /// it's an extruder-only move (standard GCode semantics). When `None`, the default travel
    /// speed is used. `apply_rates` applies the M220 speed and M221 flow percentages.
    async fn schedule_displacement(
        &self,
        mnemonic: &'static str,
        channel: hwa::CommChannel,
        action: hwa::DeferAction,
        p0_pos: &hwa::controllers::Position,
        target_wu: &TVector<Real>,
        e_delta: Real,
        feed_rate_wu_s: Option<Real>,
        apply_rates: bool,
        blocking: bool,
        event_bus: &hwa::types::EventBus,
        _order_num: u32,
        line: Option<u32>,
    ) -> Result<processing::CodeExecutionSuccess, processing::CodeExecutionFailure> {
        match self.prepare_displacement(
            mnemonic, action, p0_pos, target_wu, e_delta, feed_rate_wu_s, apply_rates, _order_num, line,
        )? {
            PreparedMove::Nothing => Ok(processing::CodeExecutionSuccess::OK),
            PreparedMove::Segment(segment) => {
                self.schedule_raw_move(
                    mnemonic,
                    channel,
                    action,
                    ScheduledMove::Move(segment, _order_num),
                    blocking,
                    event_bus,
                    _order_num,
                    line,
                )
                .await
            }
        }
    }

    /// The segment of the displacement from `p0_pos` to `target_wu` (see
    /// [Self::schedule_displacement]), without queueing it: the speed, acceleration and jerk limits
    /// along the path, the rates (M220, M221, M204) and the kinematics. Pure computation (no
    /// await): with `with-motion-core` the moves of a host are built on the main core
    fn prepare_displacement(
        &self,
        mnemonic: &'static str,
        action: hwa::DeferAction,
        p0_pos: &hwa::controllers::Position,
        target_wu: &TVector<Real>,
        e_delta: Real,
        feed_rate_wu_s: Option<Real>,
        apply_rates: bool,
        _order_num: u32,
        line: Option<u32>,
    ) -> Result<PreparedMove, processing::CodeExecutionFailure> {
        let _ = mnemonic;
        #[allow(unused_mut)]
        let mut p0_pos = *p0_pos;
        let target_wu = &self.clip_to_travel(target_wu);
        #[allow(unused_mut)]
        let mut p1_pos = p0_pos.complete_and_project(target_wu);
        #[allow(unused_mut)]
        let mut relevant_world_coords = target_wu.not_nan_coords();
        // The extruder position is always tracked as a displacement from zero
        #[cfg(feature = "with-e-axis")]
        {
            p0_pos.world_pos.set_coord(hwa::CoordSel::E, Some(math::ZERO));
            p0_pos.space_pos.set_coord(hwa::CoordSel::E, Some(math::ZERO));
            p1_pos.world_pos.set_coord(hwa::CoordSel::E, Some(e_delta));
            p1_pos.space_pos.set_coord(hwa::CoordSel::E, Some(e_delta));
            if !e_delta.is_zero() {
                relevant_world_coords = relevant_world_coords.union(hwa::CoordSel::E);
            }
        }
        #[cfg(not(feature = "with-e-axis"))]
        let _ = e_delta;
        let requested_motion_speed = feed_rate_wu_s;

        #[cfg(feature = "debug-motion")]
        hwa::info!(
            "[MotionPlanner] order_num:{:?} L:{:?} Received motion. relevant world coords: [{:?}] world: src [{:?}] {} dest: [{:?}] {}, absolute: {}, speed: {:?} {}/s",
            _order_num,
            line.unwrap_or(0),
            relevant_world_coords,
            p0_pos.world_pos.selecting(relevant_world_coords),
            Contract::WORLD_UNIT_MAGNITUDE,
            p1_pos.world_pos.selecting(relevant_world_coords),
            Contract::WORLD_UNIT_MAGNITUDE,
            self.motion_status.is_absolute_positioning(),
            requested_motion_speed,
            Contract::WORLD_UNIT_MAGNITUDE
        );

        // Boundaries
        let dts = self.motion_config.get_default_travel_speed();
        let min_speed = self.motion_config.get_min_speed();
        let max_speed = self.motion_config.get_max_speed();
        let max_feed_rate = self.motion_config.get_max_feed_rate();
        let max_accel = self.motion_config.get_max_accel();
        let max_jerk = self.motion_config.get_max_jerk();

        // Multipliers: the extruder factor (the M221 flow rate and, with volumetric extrusion, the
        // inverse of the filament cross-section, see `MotionConfig::get_e_factor`) and the M220
        // speed rate. Not applied to the firmware retraction (G10/G11), as Marlin: its length and
        // speeds are absolute (filament length)
        let (flow_rate, speed_rate) = match apply_rates {
            true => (
                self.motion_config.get_e_factor(),
                self.motion_config.get_speed_rate_as_real(),
            ),
            false => (math::ONE, math::ONE),
        };

        // Compute distance and decompose as unit vector and module.
        // When dist is zero, value is map to None (NaN).
        // In case o E dimension, flow rate factor is applied
        let ds = p1_pos.space_pos - p0_pos.space_pos;
        let relevant_space_coords = ds.not_negligible_coords();

        #[cfg(feature = "debug-motion")]
        hwa::info!(
            "[MotionPlanner] order_num:{:?} L:{:?} Relevant space coords: [{:#?}]",
            _order_num,
            line.unwrap_or(0),
            relevant_space_coords
        );

        #[cfg(feature = "debug-motion")]
        hwa::info!(
            "[MotionPlanner] order_num:{:?} L:{:?} Motion transformed to space [ src: [{:#?}] dest: [{:#?}] ] {}, speed: {:?} {}/s",
            _order_num,
            line.unwrap_or(0),
            p0_pos.space_pos.selecting(relevant_space_coords),
            p1_pos.space_pos.selecting(relevant_space_coords),
            Contract::SPACE_UNIT_MAGNITUDE,
            requested_motion_speed,
            Contract::SPACE_UNIT_MAGNITUDE,
        );

        let displacement = ds.map_values(|coord, coord_value| match coord {
            #[cfg(feature = "with-e-axis")]
            hwa::CoordSel::E => match coord_value.is_zero() {
                true => None,
                false => Some(coord_value * flow_rate),
            },
            _ => match coord_value.is_negligible() {
                true => None,
                false => Some(coord_value),
            },
        });
        let (unit_vector_dir, module_target_distance) = displacement.decompose_normal();

        // The feed rate (and the M204 acceleration) refers to the path of the motion axes (extruder
        // excluded), unless it's an extruder-only move: the path of the head in the world. On a
        // Core-XY the motors move √2 times as much as the head along X and Y (A = X + Y,
        // B = X − Y): applied to the motors, the head moved at F/√2. Cartesian: the same path in
        // both spaces; robots: the joint units (world positions are not their path)
        let feed_rate = requested_motion_speed.unwrap_or(dts);
        #[cfg(feature = "with-motion-core-xy-kinematics")]
        let path_distance = (p1_pos.world_pos - p0_pos.world_pos)
            .selecting(hwa::CoordSel::motion_relevant_axis())
            .norm2();
        #[cfg(not(feature = "with-motion-core-xy-kinematics"))]
        let path_distance = displacement
            .selecting(hwa::CoordSel::motion_relevant_axis())
            .norm2();
        let path_distance = path_distance.filter(|d| !d.is_negligible());
        // Translated to the full (motors + extruder) vector, by the ratio of both lengths
        let speed_module = match path_distance {
            Some(path_distance) => feed_rate * module_target_distance / path_distance,
            None => feed_rate,
        };
        // Compute per-axis distance
        let speed_vector: TVector<Real> = unit_vector_dir.abs() * speed_module;
        // The rest (minimum) speed along the path: the minimum speeds of the axes that move, in the
        // direction of the move (the norm of every axis minimum would overestimate it, e.g. 14.3
        // instead of 10 mm/s for an X move with X/Y/Z minimums of 10/10/2 mm/s)
        let min_speed_module = (unit_vector_dir.abs() * min_speed)
            .norm2()
            .unwrap_or(math::ZERO);
        // Clamp per-axis target speed to the physical restrictions
        let speed_vector = (speed_vector * speed_rate)
            .clamp_lower_than(max_speed)
            .clamp_lower_than(max_feed_rate);

        // Never slower than the minimum speed along the path. Not per axis: raising every slow axis
        // to its own minimum turned the direction of the move and made it faster than its feed
        // rate (a 12-axis move whose slow axes were raised to 10 º/s ran ~4% faster)
        let module_target_speed = speed_vector.norm2().unwrap_or(math::ZERO).max(min_speed_module);
        let module_target_accel = (unit_vector_dir.abs() * max_accel)
            .norm2()
            .unwrap_or(math::ZERO);
        let module_target_jerk = (unit_vector_dir.abs() * max_jerk)
            .norm2()
            .unwrap_or(math::ZERO);

        // Per-axis safety caps. The path limit L must satisfy |u_i|·L ≤ L_i for every moving axis,
        // i.e. L ≤ min_i(L_i / |u_i|). The norm-based values above are exact when all the axes share
        // the same limit, but over-estimate it when they differ (e.g. a slow Z axis in a diagonal
        // XZ move), making that axis exceed its limits (lost steps).
        let u_abs = unit_vector_dir.abs();
        let axis_cap = |limit: Real, per_axis: TVector<Real>| -> Real {
            match (per_axis / u_abs).vmin() {
                Some(cap) if cap > math::ZERO => limit.min(cap),
                _ => limit,
            }
        };
        let module_target_speed = axis_cap(axis_cap(module_target_speed, max_speed), max_feed_rate);
        // Volumetric flow limit (M200 L): the filament feed rate of the extruding moves (not of the
        // retraction and recover, nor of the retracting moves: no melt flow) is capped
        #[cfg(feature = "with-volumetric-extrusion")]
        let module_target_speed = match self.motion_config.get_volumetric().max_filament_speed() {
            Some(limit) if apply_rates && e_delta.is_defined_positive() => axis_cap(
                module_target_speed,
                TVector::new().with_coord(hwa::CoordSel::E, Some(limit)),
            ),
            _ => module_target_speed,
        };
        // The step rate the board keeps up with, all its motors together
        let module_target_speed = step_rate_cap(
            module_target_speed,
            u_abs,
            self.motion_config.get_steps_per_space_unit_as_vector(),
            Contract::MAX_STEP_RATE,
        );
        let module_target_accel = axis_cap(module_target_accel, max_accel);
        let module_target_jerk = axis_cap(module_target_jerk, max_jerk);

        // Path acceleration limit (M204, see [move_accel_limit])
        #[cfg(feature = "with-e-axis")]
        let is_extruding = !e_delta.is_zero();
        #[cfg(not(feature = "with-e-axis"))]
        let is_extruding = false;
        // No motion axis moves (their negligible displacements are unset): no square root
        let extruder_only = is_extruding
            && displacement
                .selecting(hwa::CoordSel::motion_relevant_axis())
                .not_nan_coords()
                .is_empty();
        let path_accel_limit = move_accel_limit(
            is_extruding,
            extruder_only,
            self.motion_config.get_print_accel(),
            self.motion_config.get_retract_accel(),
            self.motion_config.get_travel_accel(),
        );
        // Of the path, as the feed rate (the extruder-only moves: of the extruder)
        let module_target_accel = match (path_accel_limit, path_distance) {
            (Some(limit), Some(path_distance)) if limit.is_defined_positive() => {
                module_target_accel.min(limit * module_target_distance / path_distance)
            }
            (Some(limit), None) if limit.is_defined_positive() => module_target_accel.min(limit),
            _ => module_target_accel,
        };

        let move_result = if module_target_distance.is_negligible() {
            #[cfg(feature = "debug-motion")]
            hwa::info!(
                "[MotionPlanner] order_num:{:?} L:{:?} Discarding plan. src: [{:?}], dest: [{:?}], vmax: [ {:?}, [{:?}] ]",
                _order_num,
                line.unwrap_or(0),
                p0_pos.space_pos.selecting(relevant_space_coords),
                p1_pos.space_pos.selecting(relevant_space_coords),
                module_target_speed.rdp(3),
                speed_vector
            );
            Ok(PreparedMove::Nothing)
        } else if !module_target_speed.is_zero()
            && !module_target_accel.is_zero()
            && !module_target_jerk.is_zero()
        {
            // A segment starts and ends at rest, which can never be faster than its own target:
            // otherwise its (pinned) entry could exceed what it can brake from in its displacement
            let rest_speed = min_speed_module.min(module_target_speed);
            let segment_data = motion_control::Segment {
                speed_enter_su_s: rest_speed,
                speed_exit_su_s: rest_speed,
                #[cfg(feature = "with-motion-chaining")]
                accel_enter_su_s: math::ZERO,
                #[cfg(feature = "with-motion-chaining")]
                accel_exit_su_s: math::ZERO,
                #[cfg(feature = "with-motion-chaining")]
                speed_rest_su_s: rest_speed,
                speed_target_su_s: module_target_speed,
                displacement_su: module_target_distance,
                speed_enter_constrained_su_s: module_target_speed,
                speed_exit_constrained_su_s: module_target_speed,
                #[cfg(feature = "with-motion-chaining")]
                proj_prev: Real::one(),
                unit_vector_dir,
                src_pos: p0_pos.space_pos.selecting(relevant_space_coords),
                dest_pos: p1_pos.space_pos.selecting(relevant_space_coords),
                dest_world_pos: p1_pos.world_pos.selecting(relevant_world_coords),
                tool_power: Real::zero(),
                // The programmed speed along the path (before the M220 speed rate and the limits):
                // the reference of the laser dynamic power. Zero for the rapids (G0): no cutting
                speed_programmed_su_s: match action {
                    hwa::DeferAction::RapidMove => math::ZERO,
                    _ => speed_module,
                },
                // The K in effect at this point of the G-code: M900/M572 apply from the next move
                // planned, not to those already queued
                #[cfg(feature = "with-pressure-advance")]
                pressure_advance_k: self.motion_config.get_pressure_advance(),
                constraints: motion::Constraints {
                    v_max: module_target_speed,
                    a_max: module_target_accel,
                    j_max: module_target_jerk,
                },
                #[cfg(feature = "with-motion-chaining")]
                proj_next: Real::one(),
            };

            hwa::debug!(
                "speed: {:?} -> {:?} ",
                requested_motion_speed.unwrap_or(Real::zero()).rdp(4),
                module_target_speed.rdp(4)
            );
            hwa::debug!("speed_vector: {:?}", speed_vector.rdp(4));
            hwa::debug!("speed_rates: {:?}", speed_rate.rdp(4));
            hwa::debug!("speed_module: {:?}", module_target_speed.rdp(4));
            return Ok(PreparedMove::Segment(segment_data));
        } else {
            hwa::warn!(
                "[MotionPlanner] order_num:{:?} L:{:?} Bad plan. src: [{:?}], dest: [{:?}], vmax: [ {:?}, [{:?}] ]",
                _order_num,
                line.unwrap_or(0),
                p0_pos.space_pos.selecting(relevant_space_coords),
                p1_pos.space_pos.selecting(relevant_space_coords),
                module_target_speed,
                speed_vector
            );
            Err(processing::CodeExecutionFailure::ERR)
        };
        move_result
    }

    /// What a homing of the `requested` axes does (see [motion_control::HomingPlan]), from the
    /// last planned position. No axis, or every one: the full homing. `None` when Z is requested
    /// while X or Y is neither homed nor requested: Z is homed at the safe homing point, so their
    /// position must be known (Marlin's "Home XY first")
    #[cfg(feature = "with-homing")]
    pub fn plan_homing(&self, requested: hwa::CoordSel) -> Option<motion_control::HomingPlan> {
        use motion_control::HomingPlan;
        use hwa::CoordSel;
        let homing_axes = HomingPlan::homing_axes();
        let requested = requested.intersection(homing_axes);
        // A joint space machine (anthropomorphic legs) homes every joint at once
        let full = requested.is_empty()
            || requested == homing_axes
            || cfg!(feature = "with-motion-anthropomorphic-kinematics");
        let native_end = self.motion_config.get_native_safe_homing_point();
        if full {
            return Some(HomingPlan {
                axes: homing_axes,
                full: true,
                start: TVector::new(),
                z_clearance: None,
                end: native_end,
                park: Self::park(&native_end, homing_axes),
                homed: CoordSel::all_axis(),
            });
        }
        let homed = self.motion_status.homed_axes();
        let known = homed.intersection(homing_axes);
        let last = self.motion_status.get_last_planned_position();
        // Where the motors are: with the bed leveling, the logical Z is not the one of the frame
        #[cfg(feature = "with-mesh-leveling")]
        let last_world = last.physical_world();
        #[cfg(not(feature = "with-mesh-leveling"))]
        let last_world = last.world_pos;
        let start = self
            .motion_config
            .native_from_logical(&last_world)
            .selecting(known);
        #[allow(unused)]
        let homing_point = Contract::DEFAULT_WORLD_ORIGIN_WU;
        let xy = homing_axes.intersection(CoordSel::X.union(CoordSel::Y));
        #[allow(unused_mut)]
        let mut end = start;
        // Z first: raised to the homing height above the bed (never lowered, nor beyond its
        // travel) when it is known. Otherwise it is raised relatively: unknown afterwards
        #[allow(unused_mut)]
        let mut z_clearance = None;
        #[cfg(feature = "with-z-axis")]
        if let (Some(z), Some(bed)) = (start.z, homing_point.z) {
            let mut clear = bed + hwa::drivers::motion_driver::homing_z_raise();
            if let Some(size) = self.motion_config.get_machine_bounds().z {
                clear = clear.min(bed + size);
            }
            let target = z.max(clear);
            z_clearance = Some(target);
            end.z = Some(target);
        }
        // The homed X/Y axes end at their end-stops (the homing point, or the end of their travel
        // when homed towards their maximum)
        let endstops = self.motion_config.get_native_endstop_position();
        for coord in [CoordSel::X, CoordSel::Y] {
            if requested.contains(coord) {
                end.set_coord(coord, endstops.get_coord(coord));
            }
        }
        // Z is homed at the safe homing point: the machine ends as after the full homing
        #[cfg(feature = "with-z-axis")]
        if requested.contains(CoordSel::Z) {
            if !homed.union(requested).contains(xy) {
                return None;
            }
            for coord in [CoordSel::X, CoordSel::Y, CoordSel::Z] {
                if homing_axes.contains(coord) {
                    end.set_coord(coord, native_end.get_coord(coord));
                }
            }
        }
        // X and Y park when they moved (homed, or to the safe homing point) and the position is
        // known: the park is a planned move
        #[cfg(feature = "with-z-axis")]
        let moved = match requested.contains(CoordSel::Z) {
            true => xy,
            false => requested,
        };
        #[cfg(not(feature = "with-z-axis"))]
        let moved = requested;
        let homed = homed.union(requested);
        let park = match homed.contains(homing_axes) {
            true => Self::park(&end, moved),
            false => None,
        };
        Some(HomingPlan {
            axes: requested,
            full: false,
            start,
            z_clearance,
            end,
            park,
            homed,
        })
    }

    /// Where the homing that ends at `end` parks the X and Y of `axes`: the minimum of their travel
    /// (native: the homing point), Z as `end`. `None` when they are there already, and on a joint
    /// space machine (anthropomorphic legs: its homing ends at the home pose)
    #[cfg(feature = "with-homing")]
    #[allow(unused_mut, unused_variables)]
    fn park(end: &TVector<Real>, axes: hwa::CoordSel) -> Option<TVector<Real>> {
        let mut park = *end;
        #[cfg(all(
            any(feature = "with-x-axis", feature = "with-y-axis"),
            not(feature = "with-motion-anthropomorphic-kinematics")
        ))]
        for coord in [hwa::CoordSel::X, hwa::CoordSel::Y] {
            if axes.contains(coord) && end.get_coord(coord).is_some() {
                park.set_coord(coord, Contract::DEFAULT_WORLD_ORIGIN_WU.get_coord(coord));
            }
        }
        (park != *end).then_some(park)
    }

    /// A park: a rapid move of X and Y to `xy` (logical, the coordinates it has; Z stays) at the
    /// default travel speed, in the current G90/G91 mode. After a homing (queued right behind it,
    /// see [motion_control::HomingPlan::park]) and a bed probing (`G29`)
    #[cfg(any(feature = "with-homing", feature = "with-mesh-leveling"))]
    pub async fn plan_park(
        &self,
        channel: hwa::CommChannel,
        xy: &TVector<Real>,
        event_bus: &hwa::types::EventBus,
        order_num: u32,
        line: Option<u32>,
    ) -> Result<processing::CodeExecutionSuccess, processing::CodeExecutionFailure> {
        let planned = self.motion_status.get_last_planned_position().world_pos;
        let absolute = self.motion_status.is_absolute_positioning();
        let mut target: TVector<Real> = TVector::new();
        for coord in [hwa::CoordSel::X, hwa::CoordSel::Y] {
            if let Some(v) = xy.get_coord(coord) {
                let current = planned.get_coord(coord).unwrap_or(math::ZERO);
                target.set_coord(coord, Some(if absolute { v } else { v - current }));
            }
        }
        let speed = self.motion_config.get_default_travel_speed();
        self.plan_rapid_move(channel, target, Some(speed), event_bus, order_num, line).await
    }

    /// The (logical) position after the homing of `plan`, from `position`: only the coordinates
    /// the homing makes known change
    #[cfg(feature = "with-homing")]
    pub fn homing_end_position(
        &self,
        position: &hwa::controllers::Position,
        plan: &motion_control::HomingPlan,
    ) -> hwa::controllers::Position {
        let logical = self.motion_config.logical_from_native(&plan.end);
        // The homing finds where the motors are: with the bed leveling, the logical Z follows
        #[cfg(feature = "with-mesh-leveling")]
        return match plan.full {
            true => hwa::controllers::Position::new().complete_from_physical(&logical),
            false => position.complete_from_physical(&logical),
        };
        #[cfg(not(feature = "with-mesh-leveling"))]
        match plan.full {
            true => hwa::controllers::Position::new_with_world_projection(&logical),
            false => position.complete_and_project(&logical),
        }
    }
}

impl Clone for MotionQueue {
    fn clone(&self) -> Self {
        Self {
            defer_channel: self.defer_channel.clone(),
            ring_buffer: self.ring_buffer.clone(),
            move_planned: self.move_planned,
            available: self.available,
            motion_config: self.motion_config.clone(),
            motion_status: self.motion_status.clone(),
        }
    }
}

impl Clone for MotionPlanner {
    fn clone(&self) -> Self {
        Self {
            queue: self.queue.clone(),
            motion_driver: self.motion_driver.clone(),
            step_actuator: self.step_actuator.clone(),
        }
    }
}

#[cfg(test)]
pub mod motion_planner_test {

    /*
    #[futures_test::test]
    async fn boundary_conditions_tests() {
    use crate::hwa;
        use hwa::controllers::{LinearMicrosegmentStepInterpolator, StepPlanner};
        use printhor_hwa_common::{CommChannel, CoordSel, DeferAction, DeferEvent};
        // Test with zero values
        let segment_zero = Segment::new(0.0, 0.0, 0.0, 0.0, 0.0, Constraints::new(0.0, 0.0, 0.0));
        assert_eq!(segment_zero.compute(), Ok(()));

        // Test with very large positive values
        let segment_large = Segment::new(
            f32::MAX,
            f32::MAX,
            f32::MAX,
            f32::MAX,
            f32::MAX,
            Constraints::new(f32::MAX, f32::MAX, f32::MAX),
        );
        assert_eq!(segment_large.compute(), Ok(()));

        // Test with very small positive values (close to zero but not zero)
        let segment_small = Segment::new(
            f32::EPSILON,
            f32::EPSILON,
            f32::EPSILON,
            f32::EPSILON,
            f32::EPSILON,
            Constraints::new(f32::EPSILON, f32::EPSILON, f32::EPSILON),
        );
        assert_eq!(segment_small.compute(), Ok(()));

        // Test with negative values
        let segment_negative = Segment::new(
            -100.0,
            -100.0,
            -100.0,
            -100.0,
            -100.0,
            Constraints::new(-100.0, -100.0, -100.0),
        );
        assert_eq!(segment_negative.compute(), Ok(()));

        // Test with normal values
        let segment_normal = Segment::new(
            100.0,
            150.0,
            200.0,
            250.0,
            300.0,
            Constraints::new(400.0, 500.0, 600.0),
        );
        assert_eq!(segment_normal.compute(), Ok(()));
    }
    */

    #[futures_test::test]
    async fn receiver_receives_given_try_send_async() {
        use crate::hwa;
        type MutexType = hwa::AsyncCsMutexType;
        type ResourceType = hwa::EventBusChannelController<MutexType>;
        type EventBusMutexStrategyType = hwa::AsyncStandardStrategy<MutexType, ResourceType>;

        let event_bus = hwa::GenericEventBus::new(hwa::make_static_async_controller!(
            "EventBusChannelController",
            EventBusMutexStrategyType,
            hwa::EventBusChannelController::new(hwa::make_static_ref!(
                "EventBusChannel",
                hwa::EventBusPubSubType<MutexType>,
                hwa::EventBusPubSubType::new()
            ))
        ));

        let defer_channel: hwa::GenericDeferChannel<MutexType> =
            hwa::GenericDeferChannel::new(hwa::make_static_ref!(
                "DeferChannel",
                hwa::DeferChannelChannelType<MutexType>,
                hwa::DeferChannelChannelType::new()
            ));

        let _motion_config = hwa::make_static_sync_controller!(
            "MotionConfig",
            hwa::SyncStandardStrategy<hwa::SyncCsMutexType, hwa::controllers::MotionConfigContent>,
            hwa::controllers::MotionConfigContent::new()
        );

        let _st = event_bus.get_status().await;

        defer_channel
            .send(hwa::DeferEvent::Completed(
                hwa::DeferAction::Homing,
                hwa::CommChannel::Internal,
                1,
            ))
            .await;
        /*
        Work in progress
        */
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// M204: the extruder-only moves take the retract acceleration (the print one without it), the
    /// other extrusions the print one, and the travels the travel one
    #[test]
    fn test_move_accel_limit() {
        let (p, r, t) = (Some(Real::from_f32(800.0)), Some(Real::from_f32(1250.0)), Some(Real::from_f32(1500.0)));
        assert_eq!(move_accel_limit(true, true, p, r, t), r);
        assert_eq!(move_accel_limit(true, true, p, None, t), p);
        assert_eq!(move_accel_limit(true, false, p, r, t), p);
        assert_eq!(move_accel_limit(false, false, p, r, t), t);
        assert_eq!(move_accel_limit(false, false, p, r, None), None);
    }

    /// The step rate cap: all the motors of a move together. X alone at 400 steps/mm takes it
    /// whole; a diagonal of X and Y, half of it on each; an extruder adds its own steps; `0` caps
    /// nothing
    #[test]
    fn test_step_rate_cap() {
        let steps: TVector<Real> = hwa::make_vector_real!(x = 400.0, y = 400.0);
        let fast = Real::from_f32(500.0);
        let close = |a: Real, b: f64| (a.to_f64() - b).abs() < 1e-3 * b;
        // X alone: 64000 steps/s are 160 mm/s
        let x: TVector<Real> = hwa::make_vector_real!(x = 1.0);
        assert!(close(step_rate_cap(fast, x, steps, 64000), 160.0));
        // Slower than the cap: as it was
        assert_eq!(step_rate_cap(Real::from_f32(100.0), x, steps, 64000), Real::from_f32(100.0));
        // A diagonal (3-4-5): 64000 steps/s in all, 36571 on X and 27429 on Y
        let xy: TVector<Real> = hwa::make_vector_real!(x = 0.8, y = 0.6);
        let v = step_rate_cap(fast, xy, steps, 64000);
        assert!(close(v, 64000.0 / (1.4 * 400.0)));
        assert!(close(v * Real::from_f32(0.8 * 400.0), 64000.0 * 0.8 / 1.4));
        // No cap
        assert_eq!(step_rate_cap(fast, xy, steps, 0), fast);
        // Extruding: the extruder's steps count too
        #[cfg(feature = "with-e-axis")]
        {
            let steps: TVector<Real> = hwa::make_vector_real!(x = 400.0, e = 200.0);
            let xe: TVector<Real> = hwa::make_vector_real!(x = 0.8, e = 0.6);
            assert!(close(step_rate_cap(fast, xe, steps, 64000), 64000.0 / (0.8 * 400.0 + 0.6 * 200.0)));
        }
    }
}
