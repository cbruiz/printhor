//! Motion Step plan execution
use crate::hwa;
use crate::hwa::controllers::{MultiTimer, StepPlan};
use core::cell::UnsafeCell;
use core::future::{Future, poll_fn};
use core::task::{Context, Poll};
use embassy_sync::waitqueue::WakerRegistration;

/// The size of the timer queue: the windows the board queues ahead of the step ticker
/// ([hwa::HwiContract::U_SEGMENT_QUEUE_SIZE])
const TIMER_QUEUE_SIZE: usize = <hwa::Contract as hwa::HwiContract>::U_SEGMENT_QUEUE_SIZE as usize;

/// The slots of the queue: the windows queued, and the one being executed, which runs in its slot
/// (it is not copied out of the queue when it starts)
const TIMER_SLOTS: usize = TIMER_QUEUE_SIZE + 1;

/// Tool changes the delay line holds at most (see [ToolDelayLine]). More than the windows of the
/// longest lag (a shaper of 20 Hz: ~29 ms, three 10 ms windows plus the markers): when it is full,
/// the oldest change is applied early
#[cfg(feature = "with-input-shaping")]
const TOOL_DELAY_SLOTS: usize = 8;

/// A tool change applied by the executor
#[cfg(feature = "with-input-shaping")]
#[derive(Clone, Copy)]
enum ToolChange {
    /// Tool actions (a marker, see [StepPlan::marker]). The first variant: `Tools(NONE)` is all
    /// zeros, the free slots of [ToolDelayLine]
    Tools(hwa::controllers::ToolActions),
    /// The laser power of a window (see [StepPlan::speed_ratio])
    Window(Option<u16>),
}

/// With input shaping, the head follows the commanded motion with a lag: the time centroid of the
/// shaper (12.5 ms with ZVD at 40 Hz). The tool changes of the shaped motion (fans, the laser on
/// and off, the dynamic power of each window) are delayed by it ([StepPlan::tool_delay_us]), so that
/// they happen where the head is: otherwise a laser line ends `v·lag` short (0.6 mm at 50 mm/s) and
/// starts as much early. A FIFO of the changes with their deadline in the motion time of the
/// executor: one comparison per tick, and the changes keep their order
#[cfg(feature = "with-input-shaping")]
struct ToolDelayLine {
    /// Motion time of the executor (µs, wrapping): advanced at every tick of a plan
    clock_us: u32,
    /// The changes and their deadline (`clock_us` when they are due)
    slots: [(u32, ToolChange); TOOL_DELAY_SLOTS],
    head: u8,
    len: u8,
}

#[cfg(feature = "with-input-shaping")]
impl ToolDelayLine {
    const fn new() -> Self {
        Self {
            clock_us: 0,
            slots: [(0, ToolChange::Tools(hwa::controllers::ToolActions::NONE)); TOOL_DELAY_SLOTS],
            head: 0,
            len: 0,
        }
    }

    #[inline]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Queues a change due `delay_us` from now (never before the changes queued before it).
    /// Returns the oldest one when full: it must be applied now
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn push(&mut self, delay_us: u32, change: ToolChange) -> Option<ToolChange> {
        let early = match self.len as usize == TOOL_DELAY_SLOTS {
            true => self.pop(),
            false => None,
        };
        let mut deadline = self.clock_us.wrapping_add(delay_us);
        if self.len > 0 {
            let newest = (self.head as usize + self.len as usize - 1) % TOOL_DELAY_SLOTS;
            let last = self.slots[newest].0;
            if (deadline.wrapping_sub(last) as i32) < 0 {
                deadline = last;
            }
        }
        let tail = (self.head as usize + self.len as usize) % TOOL_DELAY_SLOTS;
        self.slots[tail] = (deadline, change);
        self.len += 1;
        early
    }

    /// The oldest change, whatever its deadline
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn pop(&mut self) -> Option<ToolChange> {
        if self.len == 0 {
            return None;
        }
        let change = self.slots[self.head as usize].1;
        self.head = ((self.head as usize + 1) % TOOL_DELAY_SLOTS) as u8;
        self.len -= 1;
        Some(change)
    }

    /// The oldest change, when due
    #[inline]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn pop_due(&mut self) -> Option<ToolChange> {
        if self.len == 0 || (self.clock_us.wrapping_sub(self.slots[self.head as usize].0) as i32) < 0 {
            return None;
        }
        self.pop()
    }
}

/// Represents the state of the soft timer driver.
/// The tool outputs, once set up ([SoftTimer::setup_tools]). An explicit tag instead of an
/// `Option`: its `None` would be a niche value of the PWM channel (255), and the executor static
/// an image in flash as large as its queue (see [StepPlan::VACANT]). `Vacant` is all zeros
#[repr(u8)]
enum ToolOutputsSlot {
    Vacant = 0,
    Set(hwa::controllers::ToolOutputs) = 1,
}

impl ToolOutputsSlot {
    #[inline(always)]
    fn as_mut(&mut self) -> Option<&mut hwa::controllers::ToolOutputs> {
        match self {
            ToolOutputsSlot::Set(outputs) => Some(outputs),
            ToolOutputsSlot::Vacant => None,
        }
    }
}

/// What the executor writes to the hardware, besides the steps: the drivers (enable, direction)
/// and the tool outputs. Written at once by the tick, or, while the step engine renders
/// ([StepPlanExecutor::render_tick]), deferred to the entry of the step train where it happens
#[derive(Clone, Copy)]
#[cfg_attr(test, derive(Debug, PartialEq))]
pub(crate) enum Output {
    /// The stepper drivers enabled
    Enable(hwa::CoordSel),
    /// The forward direction of the motors of the mask
    Direction(hwa::CoordSel, hwa::CoordSel),
    /// Tool actions
    Tools(hwa::controllers::ToolActions),
    /// The laser power (thousandths)
    Laser(u16),
    /// The layer fan power in dynamic mode (thousandths)
    #[cfg(feature = "with-fan-layer")]
    FanLayer(u16),
}

/// The filler of the arrays of outputs: the first variant, all zeros (the statics that hold them
/// stay in `.bss`)
#[cfg(any(feature = "step-engine-dma", test))]
pub(crate) const NO_OUTPUT: Output = Output::Enable(hwa::CoordSel::empty());

/// The outputs a tick deferred while rendering, in order (see [StepPlanExecutor::render_tick])
#[cfg(any(feature = "step-engine-dma", test))]
pub(crate) struct RenderOutputs {
    pub outputs: [Output; RENDER_OUTPUTS],
    /// How many there are
    pub len: u8,
    /// How many of them came before the steps of the tick
    pub pre: u8,
}

/// The outputs a tick can defer: more are written at once (counted)
#[cfg(any(feature = "step-engine-dma", test))]
pub(crate) const RENDER_OUTPUTS: usize = 12;

#[cfg(any(feature = "step-engine-dma", test))]
impl RenderOutputs {
    const fn new() -> Self {
        Self {
            outputs: [NO_OUTPUT; RENDER_OUTPUTS],
            len: 0,
            pre: 0,
        }
    }
}

/// What the step streams find at the head of the queue ([StepPlanExecutor::begin_window])
#[cfg(any(step_streams, test))]
#[derive(Clone, Copy, PartialEq, Debug)]
pub(crate) enum WindowBegin {
    /// No window: no plan queued (the motion stopped: its outputs deferred), or no actuator yet
    Idle,
    /// A watched plan (homing, probing): the step ticker runs it
    Watched,
    /// A window started: its lanes (how many), its carry ticks
    /// ([super::motion_step_plan::StepPlan::carry_ticks]), and the motors whose driver it changes
    /// (enabled, or the other way round: bit `m` for motor `m`, E 0, X 1, Y 2, Z 3)
    Window(usize, u32, u8),
}

/// How the steps of [STEP_DRIVER] are emitted (`step-engine-dma`)
#[cfg(any(feature = "step-engine-dma", test))]
#[derive(Clone, Copy, PartialEq, Debug)]
#[repr(u8)]
pub enum StepMode {
    /// Neither: nothing to step
    Idle = 0,
    /// The step engine (a timer fed by DMA) plays the plans
    Engine = 1,
    /// The tick runs the plans: the watched ones (homing, probing), whose end-stops are read at
    /// every tick
    Tick = 2,
}

#[derive(PartialEq)]
pub enum StepPlannerExecutorState {
    Idle,
    Duty,
}

/// The step ticker, as the executor sees it
#[derive(Clone, Copy, PartialEq, Debug)]
#[repr(u8)]
pub enum TickerState {
    /// Paused ([pause_ticker]): the plans queued wait for [resume_ticker]. The first variant: the
    /// executor static is all zeros
    Off = 0,
    /// Ticking
    Running = 1,
    /// Resumed, but stopped by the executor because there was nothing to step (see
    /// `HwiContract::TICKER_STOPS_WHEN_IDLE`): the next plan queued starts it again
    Idle = 2,
}

/// The driver for the soft timer, managing timed operations for stepper motors.
pub struct StepPlanExecutor {
    /// The current state of the driver: `Duty` while the plan at `head` is being executed
    pub state: StepPlannerExecutorState,

    /// The plans: at `head`, the window being executed (state `Duty`), then the `num_queued` plans
    /// waiting (the other slots are vacant, never read). A window runs in its slot, from its first
    /// tick to its last: no copy when it starts. Not `Option`s: `None` would be a niche value (not
    /// zero), and the executor static an image in flash as large as the queue (see
    /// [StepPlan::VACANT])
    queue: [StepPlan; TIMER_SLOTS],

    /// The head index of the queue.
    head: u8,

    /// The tail index of the queue.
    tail: u8,

    /// The number of step planners waiting (the window being executed is not counted).
    num_queued: u8,

    /// The step ticker: off, running, or stopped while there is nothing to step
    pub(crate) ticker: TickerState,

    /// Reference to the motion driver.
    actuator: Option<hwa::controllers::StepActuatorController>,

    /// The waker registration for waking up tasks.
    waker: WakerRegistration,

    /// Flags indicating the current enabled stepper channels.
    current_stepper_enable_flags: hwa::CoordSel,

    /// Flags indicating the current forward direction stepper channels.
    current_stepper_dir_fwd_flags: hwa::CoordSel,

    /// The number of pulses generated for each stepper channel (for debugging/testing).
    #[cfg(any(feature = "assert-motion", test))]
    pub pulses: hwa::math::TVector<u32>,

    /// The tool outputs (see [SoftTimer::setup_tools])
    tool_outputs: ToolOutputsSlot,

    /// The state of the tool outputs: every tool action applied so far
    applied_tools: hwa::controllers::ToolActions,

    /// Whether an end-stop of the watched plans triggered (see [SoftTimer::begin_watch])
    watch_triggered: bool,

    /// Steps emitted by the watched plans, per motor (see [SoftTimer::begin_watch])
    watch_steps: hwa::math::TVector<u32>,

    /// The laser power (thousandths of full power) last set by the executor (see
    /// `apply_laser_power`)
    laser_thousandths: u16,

    /// The layer fan power (thousandths of full power) last set by the executor in dynamic mode
    /// (see `apply_fan_power`)
    #[cfg(feature = "with-fan-layer")]
    fan_thousandths: u16,

    /// The tool changes of the shaped motion, delayed (see [ToolDelayLine])
    #[cfg(feature = "with-input-shaping")]
    tool_delay: ToolDelayLine,

    /// The lag of the head stamped on the plans queued from now on (see
    /// [SoftTimer::set_tool_delay_us])
    #[cfg(feature = "with-input-shaping")]
    tool_delay_stamp_us: u16,

    /// While the step engine renders a tick ([Self::render_tick]): the outputs are deferred
    #[cfg(any(feature = "step-engine-dma", test))]
    rendering: bool,

    /// The outputs deferred by the tick being rendered
    #[cfg(any(feature = "step-engine-dma", test))]
    pub(crate) render_outputs: RenderOutputs,

    /// Where in the tick rendered its motors stepped (see [StepPlan::next_timed]): those of its
    /// steps only
    #[cfg(any(feature = "step-engine-dma", test))]
    pub(crate) render_at: [u8; 4],

    /// The outputs written at once while rendering: more than a tick can defer
    #[cfg(any(feature = "step-engine-dma", test))]
    pub(crate) early_outputs: u32,

    /// Who emits the steps (`step-engine-dma`): nobody, the step engine or the step ticker. Not
    /// idle while the step engine plays entries not yet played: a flush waits for them
    #[cfg(any(feature = "step-engine-dma", test))]
    pub(crate) mode: StepMode,

    /// The tests of the step engine: the plans run without a step actuator, and the outputs are
    /// recorded here instead of written (the step and tool traces of the simulator are global)
    #[cfg(test)]
    pub(crate) headless: Option<std::vec::Vec<Output>>,
}

impl StepPlanExecutor {
    /// Tries to consume the next `StepPlanner` from the queue and setup the current timer.
    ///
    /// This method checks if there are any `StepPlanner` instances queued. If there are, it
    /// dequeues the next one, sets it as the current step planner, and initializes the timer
    /// for the next operation. It also updates the stepper enable and direction flags as
    /// necessary.
    ///
    /// # Returns
    ///
    /// * `true` - If a `StepPlanner` was successfully dequeued and set up.
    /// * `false` - If the queue was empty and there's no work to do.
    ///
    /// # Panics
    ///
    /// This method panics if:
    ///
    /// * The driver instance is not available.
    /// * It is unable to lock the driver.
    /// * It encounters an unexpected state, such as being unable to dequeue a `StepPlanner`.
    ///
    /// # Examples
    ///
    /// ```
    /// // Assuming you have a `SoftTimerDriver` instance named `driver`
    /// let result = driver.try_consume();
    /// ```
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn try_consume(&mut self) -> bool {
        // The window executed so far is over: its slot is free
        if self.state == StepPlannerExecutorState::Duty {
            self.state = StepPlannerExecutorState::Idle;
            self.advance_head();
        }
        // Markers (tool actions only) and dropped plans take no time: the loop goes on with the
        // next plan in the same tick
        loop {
            if self.num_queued == 0 {
                self.state = StepPlannerExecutorState::Idle;
                // The motion stopped: the delayed tool changes are due (the head stopped too)
                #[cfg(feature = "with-input-shaping")]
                while let Some(change) = self.tool_delay.pop() {
                    if !crate::tasks::task_stepper::motion_aborted() {
                        self.apply_change(change);
                    }
                }
                // The motion stopped: so does the laser in dynamic mode (M4). The layer fan in
                // dynamic mode (M106 D1) goes back to its minimum
                self.apply_laser_power(None, true);
                #[cfg(feature = "with-fan-layer")]
                if self.fan_dynamic() {
                    self.apply_fan_power(0);
                }
                // Quickly return as there is no work to do
                return false;
            }
            // Never: `head` is always a slot of the queue
            let Some(next) = self.queue.get(self.head as usize) else {
                return false;
            };
            // Plans without steps (tool actions, the rest of a move stopped by its end-stop) need
            // no actuator
            let dropped = next.watch.is_some() && self.watch_triggered;
            let marker = next.is_marker();
            // Checked before dequeuing: the plan stays queued (and accounted) until the actuator
            // is set up, instead of being dropped while still counted in `num_queued`.
            #[cfg(test)]
            let headless = self.headless.is_some();
            #[cfg(not(test))]
            let headless = false;
            if !(marker || dropped || headless) && self.actuator.is_none() {
                hwa::error!("try_consume: actuator not initialized");
                return false;
            }
            // The step engine does not render the watched plans: it stops before them, and the
            // tick runs them (their end-stops are read at every tick)
            #[cfg(any(feature = "step-engine-dma", test))]
            if self.rendering && next.watch.is_some() && !dropped {
                return false;
            }
            // Nor does the step ticker run the others: it stops before them, and hands them back
            // to the step engine (see `do_tick`). Also in the tests, where only the step engine's
            // hand-over sets that mode (the integration scenarios step without it)
            #[cfg(any(feature = "step-engine-dma", test))]
            if !self.rendering && self.mode == StepMode::Tick && next.watch.is_none() && !marker {
                return false;
            }
            self.num_queued -= 1;

            // The rest of a homing (or probing) move whose end-stop already triggered
            if dropped {
                hwa::trace!("u-segment dropped (end-stop triggered)");
                self.advance_head();
                continue;
            }
            // Tool actions: applied right after the windows queued before them. Not while the
            // motion is being aborted (M410/M112): the queued ones are discarded with the motion
            if !next.tools.is_empty() && !crate::tasks::task_stepper::motion_aborted() {
                let tools = next.tools;
                #[cfg(feature = "with-input-shaping")]
                self.schedule(ToolChange::Tools(tools), next.tool_delay_us);
                #[cfg(not(feature = "with-input-shaping"))]
                self.apply_tools(&tools);
            }
            if marker {
                self.advance_head();
                continue;
            }

            // The window starts, in its slot (the actuator is set up: checked above)
            let Some(plan) = self.queue.get_mut(self.head as usize) else {
                return false;
            };
            plan.reset();

            cfg_if::cfg_if! {
                if #[cfg(feature = "with-motion-broadcast")] {
                    // The motion driver moves (homing) are not broadcast, as before
                    if plan.watch.is_none() {
                        if let Some(pins) = self.actuator.as_ref()
                            && pins.broadcast_channel.try_send(hwa::MotionBroadcastEvent::Delta(plan.delta)).is_err()
                        {
                            hwa::warn!("Unable to broadcast: Overflow");
                        }
                        plan.step_at_once();
                    }
                }
            }

            cfg_if::cfg_if! {
                if #[cfg(feature = "debug-signals")] {
                    use core::ops::BitAnd;
                    let dir_mask = hwa::CoordSel::all_axis().bitand(
                        (hwa::CoordSel::Y | hwa::CoordSel::X).complement()
                    );
                    if let Some(pins) = self.actuator.as_ref() {
                        pins.set_forward_direction(hwa::CoordSel::Y, hwa::CoordSel::Y);
                    }
                }
                else {
                    let dir_mask = hwa::CoordSel::all_axis();
                }
            }

            let (enable, dir_fwd) = (plan.stepper_enable_flags, plan.stepper_dir_fwd_flags);
            let speed_ratio = plan.speed_ratio;
            #[cfg(feature = "with-input-shaping")]
            let tool_delay_us = plan.tool_delay_us;
            #[cfg(feature = "with-fan-layer")]
            let fan_speed_ratio = plan.fan_speed_ratio;
            if self.current_stepper_enable_flags != enable {
                self.output(Output::Enable(enable));
                self.current_stepper_enable_flags = enable;
            }
            if self.current_stepper_dir_fwd_flags != dir_fwd {
                self.output(Output::Direction(dir_fwd, dir_mask));
                self.current_stepper_dir_fwd_flags = dir_fwd;
            }
            // The laser power of the window (rapids off, M4 dynamic), with its first step (where
            // the head is, with input shaping). Only when it can change something (the laser on,
            // or tool actions still delayed that may turn it on): otherwise, without a laser, every
            // window would keep the delay line busy for nothing
            #[cfg(feature = "with-input-shaping")]
            if self.cutter_on() || !self.tool_delay.is_empty() {
                self.schedule(ToolChange::Window(speed_ratio), tool_delay_us);
            }
            #[cfg(not(feature = "with-input-shaping"))]
            self.apply_laser_power(speed_ratio, false);
            // The layer fan power in dynamic mode (M106 D1), at once: its inertia (tenths of a
            // second) dwarfs the lag of the shaped motion
            #[cfg(feature = "with-fan-layer")]
            if self.fan_dynamic() {
                self.apply_fan_power(fan_speed_ratio);
            }
            hwa::trace!("u-segment dequeued");
            self.state = StepPlannerExecutorState::Duty;
            return true;
        }
    }

    /// The slot after `head` (the slots wrap around)
    #[inline(always)]
    fn advance_head(&mut self) {
        self.head += 1;
        if self.head as usize == TIMER_SLOTS {
            self.head = 0;
        }
    }

    /// Applies a tool change `delay_us` after now (see [ToolDelayLine]): at once without delay and
    /// nothing delayed before it
    #[cfg(feature = "with-input-shaping")]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn schedule(&mut self, change: ToolChange, delay_us: u16) {
        if delay_us == 0 && self.tool_delay.is_empty() {
            self.apply_change(change);
        } else if let Some(early) = self.tool_delay.push(delay_us.into(), change) {
            self.apply_change(early);
        }
    }

    /// One tick of motion time: the delayed tool changes due are applied (discarded while the
    /// motion is being aborted, as the queued ones)
    #[cfg(feature = "with-input-shaping")]
    #[inline]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn tick_tool_delay(&mut self) {
        // Nothing delayed (the usual case): one comparison. The clock only has to run while
        // something waits on it
        if self.tool_delay.is_empty() {
            return;
        }
        self.tool_delay.clock_us = self
            .tool_delay
            .clock_us
            .wrapping_add(crate::tasks::task_stepper::STEPPER_PLANNER_CLOCK_PERIOD_US);
        while let Some(change) = self.tool_delay.pop_due() {
            if !crate::tasks::task_stepper::motion_aborted() {
                self.apply_change(change);
            }
        }
    }

    /// Whether the laser (or spindle) is on: the laser power of the windows matters
    #[cfg(feature = "with-input-shaping")]
    #[inline]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn cutter_on(&self) -> bool {
        matches!(
            self.applied_tools.cutter,
            Some(hwa::controllers::CutterState::Clockwise(_) | hwa::controllers::CutterState::CounterClockwise(_))
        )
    }

    /// Whether the layer fan is in dynamic mode (`M106 D1`): the speed of the windows matters. A
    /// comparison, inlined: the only cost of the dynamic fan per window while it is not used
    #[cfg(feature = "with-fan-layer")]
    #[inline(always)]
    fn fan_dynamic(&self) -> bool {
        matches!(self.applied_tools.fan_layer_dynamic, Some(hwa::controllers::Switch::On))
    }

    #[cfg(feature = "with-input-shaping")]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn apply_change(&mut self, change: ToolChange) {
        match change {
            ToolChange::Tools(actions) => self.apply_tools(&actions),
            ToolChange::Window(speed_ratio) => self.apply_laser_power(speed_ratio, false),
        }
    }

    /// Applies tool actions to the outputs (when set up) and to the tool state
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn apply_tools(&mut self, actions: &hwa::controllers::ToolActions) {
        self.applied_tools.merge(actions);
        self.output(Output::Tools(*actions));
        if let Some(cutter) = actions.cutter {
            // As set by `ToolOutputs::apply`: off in dynamic mode (M4) until a window sets it
            self.laser_thousandths = match cutter {
                hwa::controllers::CutterState::Clockwise(power) => u16::from(power) * 10,
                _ => 0,
            };
        }
        // The layer fan in dynamic mode (M106 D1): at its minimum (the M106 power) until a window
        // raises it (`ToolOutputs::apply` has just set its M106 power: written again). Back at its
        // M106 power when the mode ends (D0). Only on M106 (rare)
        #[cfg(feature = "with-fan-layer")]
        if actions.fan_layer.is_some() || actions.fan_layer_dynamic.is_some() {
            if self.fan_dynamic() {
                self.fan_thousandths = u16::MAX;
                self.apply_fan_power(0);
            } else if actions.fan_layer_dynamic == Some(hwa::controllers::Switch::Off) {
                let thousandths = u16::from(self.applied_tools.fan_layer.unwrap_or(0)) * 10;
                self.output(Output::FanLayer(thousandths));
            }
        }
    }

    /// The layer fan power along the motion in dynamic mode (`M106 D1`, see
    /// [hwa::controllers::adaptive_fan_thousandths]), when a window starts (`speed_ratio` of the
    /// window, see [StepPlan::fan_speed_ratio]) or the motion stops (zero): its M106 power at
    /// least, rising with the speed of the window up to full power; the minimum over the windows
    /// that do not extrude and while stopped. Called only in dynamic mode (see `fan_dynamic`): an
    /// integer product and a comparison per window, the PWM written only when it changes
    #[cfg(feature = "with-fan-layer")]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn apply_fan_power(&mut self, speed_ratio: u16) {
        let Some(thousandths) = hwa::controllers::dynamic_fan_thousandths(&self.applied_tools, speed_ratio)
        else {
            return;
        };
        if thousandths != self.fan_thousandths {
            self.fan_thousandths = thousandths;
            self.output(Output::FanLayer(thousandths));
        }
    }

    /// The laser power along the motion (as GRBL laser mode), when a window starts (`stopped`
    /// false, `speed_ratio` of the window) or the motion stops (`stopped`):
    /// * `M3` (constant power): the programmed power over the cutting moves, off over the
    ///   windows without a programmed speed (rapids, homing). Kept while stopped (a dwell burns).
    /// * `M4` (dynamic power): scaled by the speed ratio of the window (see
    ///   [hwa::controllers::dynamic_power_thousandths]), off over the rapids and homing, and off
    ///   while stopped.
    /// * Off (`M5`): nothing.
    ///
    /// Only written when it changes
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn apply_laser_power(&mut self, speed_ratio: Option<u16>, stopped: bool) {
        use hwa::controllers::CutterState;
        let thousandths = match (self.applied_tools.cutter, stopped) {
            (Some(CutterState::CounterClockwise(_)), true) => 0,
            (Some(CutterState::CounterClockwise(power)), false) => {
                hwa::controllers::dynamic_power_thousandths(power, speed_ratio)
            }
            (Some(CutterState::Clockwise(power)), false) => match speed_ratio {
                Some(_) => u16::from(power) * 10,
                None => 0,
            },
            _ => return,
        };
        if thousandths != self.laser_thousandths {
            self.laser_thousandths = thousandths;
            self.output(Output::Laser(thousandths));
        }
    }

    /// Writes an output, at once or, while the step engine renders, deferred to its entry (see
    /// [Self::render_tick])
    #[inline]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn output(&mut self, output: Output) {
        #[cfg(any(feature = "step-engine-dma", test))]
        if self.rendering {
            let buffer = &mut self.render_outputs;
            if let Some(slot) = buffer.outputs.get_mut(buffer.len as usize) {
                *slot = output;
                buffer.len += 1;
                return;
            }
            // More outputs in a tick than it can defer (never seen): written now, early
            self.early_outputs += 1;
        }
        self.apply_output(output);
    }

    /// Writes an output to the hardware: the drivers through the step actuator, the tools to
    /// their outputs (when set up)
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    pub(crate) fn apply_output(&mut self, output: Output) {
        #[cfg(test)]
        if let Some(log) = self.headless.as_mut() {
            log.push(output);
            return;
        }
        match output {
            Output::Enable(flags) => {
                if let Some(pins) = self.actuator.as_ref() {
                    pins.enable_steppers(flags);
                }
            }
            Output::Direction(forward, mask) => {
                if let Some(pins) = self.actuator.as_ref() {
                    pins.set_forward_direction(forward, mask);
                }
            }
            Output::Tools(actions) => {
                if let Some(outputs) = self.tool_outputs.as_mut() {
                    outputs.apply(&actions);
                }
                #[cfg(all(test, feature = "native"))]
                hwa::controllers::tool_trace::record(&actions);
            }
            Output::Laser(thousandths) => {
                if let Some(outputs) = self.tool_outputs.as_mut() {
                    outputs.set_laser_thousandths(thousandths);
                }
                #[cfg(all(test, feature = "native"))]
                hwa::controllers::tool_trace::record_laser(thousandths);
            }
            #[cfg(feature = "with-fan-layer")]
            Output::FanLayer(thousandths) => {
                if let Some(outputs) = self.tool_outputs.as_mut() {
                    outputs.set_fan_layer_thousandths(thousandths);
                }
            }
        }
    }

    /// One tick of a watched plan (homing, probing): the end-stops are checked before stepping,
    /// so that no step is emitted once one triggered (latency: one tick). Returns the channels
    /// to step
    #[inline]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn watch_tick(&mut self, endstops: hwa::CoordSel, channels: hwa::CoordSel) -> hwa::CoordSel {
        // Without end-stops there are no watched plans (no homing, no probing): nothing to read
        #[cfg(feature = "with-endstops")]
        if !endstops.is_empty()
            && self
                .actuator
                .as_ref()
                .is_some_and(|pins| pins.end_stop_triggered(endstops))
        {
            hwa::debug!("ENDSTOP TRIGGERED");
            self.watch_triggered = true;
            if let Some(plan) = self.queue.get_mut(self.head as usize) {
                plan.cancel();
            }
            return hwa::CoordSel::empty();
        }
        #[cfg(not(feature = "with-endstops"))]
        let _ = endstops;
        self.watch_steps.increment(channels, 1);
        channels
    }

    /// Notifies the system that there are queued items to process.
    ///
    /// This method is typically called to wake up any tasks waiting on the
    /// completion of the queue processing. It ensures that the system checks
    /// the queue for any new items to process.
    ///
    /// If the number of queued items is less than `TIMER_QUEUE_SIZE`, it
    /// triggers the waker to continue processing the queue.
    ///
    /// # Examples
    ///
    /// ```
    /// // Assuming you have a `SoftTimerDriver` instance named `driver`
    /// driver.notify();
    /// ```
    #[inline]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    pub fn notify(&mut self) {
        // The check inline: the wake (embassy's) is only called when a task waits
        if (self.num_queued as usize) < TIMER_QUEUE_SIZE && self.waker.occupied() {
            self.waker.wake();
        }
    }

    /// Handles the interrupt routine for the timer.
    ///
    /// This method is called when a timer interrupt occurs. It processes the current state
    /// of the timer and steps through the queue of `StepPlanner` instances. The method
    /// performs the following steps:
    ///
    /// 1. If the current state is idle, it attempts to consume the next item in the queue.
    /// 2. If an item was consumed, it updates the tick count by the stepper planner clock period.
    /// 3. Processes the next step based on the current timer.
    /// 4. If the timer interval has been completed, it attempts to consume the next item
    ///    in the queue and set the state to either Duty or Idle.
    /// 5. Notifies the system about any pending items in the queue.
    ///
    /// # Panics
    ///
    /// This method will panic if:
    ///
    /// * It encounters an unexpected state, such as being unable to process the next step.
    ///
    /// # Examples
    ///
    /// ```
    /// // Assuming you have a `SoftTimerDriver` instance named `driver`
    /// driver.on_interrupt();
    /// ```
    /// Returns the channels stepped in this tick (maybe none), or `None` when the tick found
    /// nothing to execute (idle)
    #[inline]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    pub fn on_interrupt(&mut self) -> Option<hwa::CoordSel> {
        self.tick::<false>()
    }

    /// One tick of the step engine's renderer, ahead of time: as [Self::on_interrupt], but the
    /// steps are returned instead of emitted, and the outputs (drivers, tools) are deferred in
    /// [Self::render_outputs], before or after the steps of the tick, for the renderer to place
    /// them where the tick plays. `None`: nothing to render (no plan; or a watched one, which the
    /// tick runs)
    #[cfg(any(step_train, test))]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    pub(crate) fn render_tick(&mut self) -> Option<hwa::CoordSel> {
        self.rendering = true;
        self.render_outputs.len = 0;
        self.render_outputs.pre = 0;
        let stepped = self.tick::<true>();
        if stepped.is_none() {
            // An idle tick: whatever it wrote comes after the last steps
            self.render_outputs.pre = 0;
        }
        self.rendering = false;
        stepped
    }

    /// Up to `max` ticks of the renderer ([Self::render_tick]) in one go: while they step nothing
    /// and defer no output. Returns how many did so, and the result of the tick that ended the run
    /// (its steps, or `None` when idle; its outputs in [Self::render_outputs]), unless `max` such
    /// ticks were rendered (`None`)
    #[cfg(any(step_train, test))]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    pub(crate) fn render_ticks(&mut self, max: u32) -> (u32, Option<Option<hwa::CoordSel>>) {
        let mut quiet = 0;
        while quiet < max {
            match self.render_tick() {
                Some(channels) if channels.is_empty() && self.render_outputs.len == 0 => quiet += 1,
                other => return (quiet, Some(other)),
            }
        }
        (quiet, None)
    }

    /// The next window for the step streams (`motion_step_streams`), started as a tick would
    /// start it: its tool actions, its drivers and its laser power are deferred in
    /// [Self::render_outputs] (before its steps). Its lanes into `lanes`. A window started stays at
    /// the head of the queue until [Self::end_window]. Nothing queued: the motion stops (the laser
    /// off in M4, the delayed tool changes, deferred too) only when `stop` says it does (the
    /// windows played: the step streams run ahead of the motion, and the next plan may come yet)
    #[cfg(any(step_streams, test))]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    pub(crate) fn begin_window(&mut self, lanes: &mut [super::motion_step_plan::DdaLane; 4], stop: bool) -> WindowBegin {
        self.render_outputs.len = 0;
        self.render_outputs.pre = 0;
        if !stop && self.state == StepPlannerExecutorState::Idle && self.num_queued == 0 {
            return WindowBegin::Idle;
        }
        self.rendering = true;
        let (enable, forward) = (self.current_stepper_enable_flags, self.current_stepper_dir_fwd_flags);
        let begun = self.state == StepPlannerExecutorState::Duty || self.try_consume();
        self.rendering = false;
        if !begun {
            return match self.next_is_watched() {
                true => WindowBegin::Watched,
                false => WindowBegin::Idle,
            };
        }
        let changed = (enable ^ self.current_stepper_enable_flags) | (forward ^ self.current_stepper_dir_fwd_flags);
        let changed = changed.bits() as u16 & hwa::step_engine::MOTOR_BITS;
        let width = crate::tasks::task_stepper::STEPPER_PLANNER_CLOCK_PERIOD_US;
        match self.queue.get(self.head as usize) {
            Some(plan) => WindowBegin::Window(plan.dda_lanes(lanes), plan.carry_ticks(width), (changed >> 2) as u8),
            None => WindowBegin::Idle,
        }
    }

    /// The next delayed tool change (input shaping, see [ToolDelayLine]) due within the first
    /// `ticks` ticks of the window started: applied (its outputs deferred in
    /// [Self::render_outputs]), and the tick it is due at (from 1: before the steps of that tick),
    /// as [Self::tick] would apply it. Discarded while the motion is aborted, as there
    #[cfg(any(step_streams, test))]
    pub(crate) fn pop_delayed(&mut self, ticks: u32) -> Option<u32> {
        #[cfg(feature = "with-input-shaping")]
        {
            let line = &self.tool_delay;
            let deadline = line.slots.get(line.head as usize).map(|slot| slot.0).filter(|_| line.len > 0)?;
            let width = crate::tasks::task_stepper::STEPPER_PLANNER_CLOCK_PERIOD_US;
            // The tick advances the clock and applies what is due then (a division: rare)
            let tick = match deadline.wrapping_sub(line.clock_us) as i32 {
                ahead if ahead <= 0 => 1,
                ahead => (ahead as u32).div_ceil(width.max(1)).max(1),
            };
            if tick > ticks {
                return None;
            }
            let change = self.tool_delay.pop()?;
            self.rendering = true;
            self.render_outputs.len = 0;
            self.render_outputs.pre = 0;
            if !crate::tasks::task_stepper::motion_aborted() {
                self.apply_change(change);
            }
            self.rendering = false;
            Some(tick)
        }
        #[cfg(not(feature = "with-input-shaping"))]
        {
            let _ = ticks;
            None
        }
    }

    /// The window started by [Self::begin_window] is over: its `ticks` ticks produced (its last
    /// step in the last one), `steps` steps per motor (E, X, Y, Z). Its slot is free, as the tick
    /// frees it
    #[cfg(any(step_streams, test))]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    pub(crate) fn end_window(&mut self, ticks: u32, steps: [u32; 4]) {
        // Not every build reads both
        let _ = (ticks, steps);
        // The clock of the delayed tool changes runs while something waits on it (see
        // `tick_tool_delay`): what is left waited the whole window
        #[cfg(feature = "with-input-shaping")]
        if !self.tool_delay.is_empty() {
            let width = crate::tasks::task_stepper::STEPPER_PLANNER_CLOCK_PERIOD_US;
            self.tool_delay.clock_us = self.tool_delay.clock_us.wrapping_add(ticks.wrapping_mul(width));
        }
        #[cfg(feature = "assert-motion")]
        for (m, n) in steps.iter().enumerate() {
            if *n > 0 {
                let motor = hwa::CoordSel::from_bits_retain(1 << (m + 2));
                self.pulses.apply(|c, val| {
                    let v = val.unwrap_or(0);
                    if motor.contains(c.into()) { Some(v + n) } else { Some(v) }
                });
            }
        }
        if self.state == StepPlannerExecutorState::Duty {
            self.state = StepPlannerExecutorState::Idle;
            self.advance_head();
        }
        self.notify();
    }

    /// Whether steps are still queued, being executed or, with the step engine, played (what a
    /// flush waits for)
    #[inline]
    fn is_busy(&self) -> bool {
        #[cfg(feature = "step-engine-dma")]
        let playing = self.mode != StepMode::Idle;
        #[cfg(not(feature = "step-engine-dma"))]
        let playing = false;
        self.num_queued > 0 || self.state != StepPlannerExecutorState::Idle || playing
    }

    /// Whether plans are queued and the first one is watched (homing, probing: the tick runs it)
    #[cfg(any(feature = "step-engine-dma", test))]
    pub(crate) fn next_is_watched(&self) -> bool {
        self.state == StepPlannerExecutorState::Idle
            && self.num_queued > 0
            && self
                .queue
                .get(self.head as usize)
                .is_some_and(|plan| plan.watch.is_some() && !(plan.is_marker() || self.watch_triggered))
    }

    /// Whether there is something to step: a window being executed or plans queued
    #[cfg(any(feature = "step-engine-dma", test))]
    #[inline]
    pub(crate) fn has_work(&self) -> bool {
        self.num_queued > 0 || self.state == StepPlannerExecutorState::Duty
    }

    /// Plans queued, or the stepping resumed (`step-engine-dma`): the step engine's interrupt is
    /// pended, which renders them, or hands them to the step ticker (the watched ones). Nothing
    /// while the step ticker runs them: it hands them back when they are over (see `do_tick`)
    #[cfg(feature = "step-engine-dma")]
    #[inline]
    fn kick(&mut self) {
        if self.ticker == TickerState::Off {
            return;
        }
        match self.mode {
            StepMode::Idle if self.has_work() => {
                self.mode = StepMode::Engine;
                super::engine_pend();
            }
            StepMode::Engine => super::engine_pend(),
            _ => {}
        }
    }

    /// A tick of the plans: emitted by the step interrupt, or rendered for the step engine
    #[inline(always)]
    fn tick<const RENDER: bool>(&mut self) -> Option<hwa::CoordSel> {
        core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);

        if self.state == StepPlannerExecutorState::Idle && !self.try_consume() {
            if !RENDER {
                // The step rate benchmark of M801 ends its run at its first idle tick
                #[cfg(feature = "mcu-bench")]
                crate::motion::mcu_bench::on_idle_tick();
                // Nothing more to step: the ticker stops until a plan is queued (where the board
                // can, see `HwiContract::TICKER_STOPS_WHEN_IDLE`). This idle tick was its last one:
                // what the motion stopping does (the laser off in M4, the delayed tool changes) is
                // done. Not with plans still queued (no actuator yet): the next ticks start them
                if <hwa::Contract as hwa::HwiContract>::TICKER_STOPS_WHEN_IDLE
                    && self.ticker == TickerState::Running
                    && self.num_queued == 0
                {
                    self.ticker = TickerState::Idle;
                }
            }
            self.notify();
            return None;
        }
        // The delayed tool changes now due
        #[cfg(feature = "with-input-shaping")]
        self.tick_tool_delay();

        // In this point, state is Duty: the window at `head` (never missing: the tick is then
        // just skipped, the interrupt never panics)
        let Some(plan) = self.queue.get_mut(self.head as usize) else {
            return Some(hwa::CoordSel::empty());
        };
        let width = crate::tasks::task_stepper::STEPPER_PLANNER_CLOCK_PERIOD_US;
        // Rendered: where in the tick the steps are due too (the engine plays them there)
        #[cfg(any(feature = "step-engine-dma", test))]
        let channels = match RENDER {
            true => plan.next_timed(width, &mut self.render_at),
            false => plan.next(width),
        };
        #[cfg(not(any(feature = "step-engine-dma", test)))]
        let channels = plan.next(width);
        let channels = channels.unwrap_or(hwa::CoordSel::empty());
        let stepped = match plan.watch {
            None => channels,
            Some(endstops) => self.watch_tick(endstops, channels),
        };
        if RENDER {
            #[cfg(any(feature = "step-engine-dma", test))]
            {
                self.render_outputs.pre = self.render_outputs.len;
            }
            #[cfg(feature = "assert-motion")]
            self.count_pulses(stepped);
        } else {
            self.apply(stepped);
        }

        // A window is only closed once all its steps were emitted. When a window carries more
        // steps than ticks (feed rate above one step per tick, or rounding at the max feed rate)
        // it is stretched by the few ticks required instead of silently dropping the remaining
        // steps (which used to be lost without being accounted in the position).
        if self.queue.get(self.head as usize).is_some_and(StepPlan::is_done) {
            if self.try_consume() {}
            cfg_if::cfg_if! {
                if #[cfg(feature = "debug-signals")] {
                    match self.actuator.as_ref() {
                        None => {}
                        Some(pins) => {
                            pins.set_forward_direction(hwa::CoordSel::empty(), hwa::CoordSel::Y);
                        }
                    }
                }
            }
            self.notify();
        }
        Some(stepped)
    }

    /// Applies the current stepper channel.
    ///
    /// This method is responsible for applying the changes to the stepper motor based on the given channel.
    /// It checks if the channel is empty and returns `true` if it is. If the channel is not empty, it attempts
    /// to lock the driver and apply the step through the configured stepper pins.
    ///
    /// # Parameters
    ///
    /// - `_channel`: The stepper channel to apply.
    ///
    /// # Returns
    ///
    /// - `true` if the stepper channel was successfully applied or if the channel is empty.
    /// - `false` if the driver is unavailable.
    ///
    /// If the `pulsed` feature is enabled, this method will attempt to output a pulse to the stepper pin.
    /// Otherwise, it will toggle the stepper pin.
    ///
    /// # Panics
    ///
    /// This method will panic if the driver is set but cannot be locked or if the driver instance is not set when
    /// the "debug-signals" feature is enabled.
    ///
    /// # Examples
    ///
    /// ```
    /// // Assuming a `StepperChannel` instance named `channel` and a mutable reference of `SoftTimerDriver` named `driver`
    /// let is_applied = driver.apply(channel);
    /// ```
    #[inline]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn apply(&mut self, channels: hwa::CoordSel) -> bool {
        if channels.is_empty() {
            true
        } else {
            match self.actuator.as_ref() {
                None => false,
                Some(actuator) => {
                    cfg_if::cfg_if! {
                        if #[cfg(feature = "pulsed")] {
                            compile_error!("feature `pulsed` is not yet implemented");
                            //actuator.step_pin_high(channels);
                            //s_block_for(STEPPER_PULSE_WIDTH_US);
                            //actuator.step_pin_high(channels);
                        }
                        else {
                            // Straight to the port where the board can: one write for every pin,
                            // without the actuator's mutex (see `HwiContract::STEP_TOGGLE_DIRECT`)
                            if <hwa::Contract as hwa::HwiContract>::STEP_TOGGLE_DIRECT {
                                <hwa::Contract as hwa::HwiContract>::step_toggle_direct(channels);
                            } else {
                                actuator.step_toggle(channels);
                            }
                        }
                    }
                    #[cfg(feature = "assert-motion")]
                    self.count_pulses(channels);
                    true
                }
            }
        }
    }

    /// Counts the steps of `channels` (`assert-motion`: what [SoftTimer::flush] returns)
    #[cfg(feature = "assert-motion")]
    fn count_pulses(&mut self, channels: hwa::CoordSel) {
        self.pulses.apply(|c, val| {
            let v = val.unwrap_or(0);
            if channels.contains(c.into()) { Some(v + 1) } else { Some(v) }
        });
    }
}

/// The `SoftTimer` struct encapsulates a timer mechanism that coordinates
/// stepper motor operations with various functional capabilities based
/// on associated feature flags. It uses a critical section for synchronization
/// of operations reactive to events.
///
/// # Fields
///
/// - `0`: A mutex protected, reference-counted cell containing the soft timer driver.
///
/// # Features
///
/// - `assert-motion`: If enabled, exposes additional debugging capabilities
///   for motion and pulse counts.
/// - `test`: Enables testing mode for the struct.
///
/// # Example
///
/// ```
/// // Instantiating a new SoftTimer.
/// let timer = SoftTimer::new();
///
/// // Setting up the SoftTimer with a motion driver reference.
/// let motion_driver_ref = ...; // Provide a motion driver reference
/// timer.setup(motion_driver_ref);
///
/// // Pushing a multi-timer segment onto the queue.
/// let multi_timer = ...; // Define a multi-timer
/// let stepper_enable_flags = StepperChannel::X; // Enable X channel
/// let stepper_dir_fwd_flags = StepperChannel::X; // Forward direction for X channel
/// let push_future = timer.push(multi_timer, stepper_enable_flags, stepper_dir_fwd_flags);
/// ```
pub struct SoftTimer(pub ExecutorCell);

/// The state of the step executor, shared by the step ticker (its interrupt) and the tasks: every
/// access is in a critical section, as with a `critical_section::Mutex<RefCell<_>>`, without the
/// `RefCell`. Its borrow flag was an out-of-line call and a panic path on every tick of the step
/// interrupt; here the exclusion of the critical section is the only guard (see [Self::with])
pub struct ExecutorCell(UnsafeCell<StepPlanExecutor>);

// SAFETY: as `critical_section::Mutex<RefCell<StepPlanExecutor>>`, which is `Sync` because the
// executor is `Send` (asserted below): the executor is only reached in a critical section
unsafe impl Sync for ExecutorCell {}

const _: () = {
    const fn shared_across_contexts<T: Send>() {}
    shared_across_contexts::<StepPlanExecutor>();
};

impl ExecutorCell {
    const fn new(executor: StepPlanExecutor) -> Self {
        Self(UnsafeCell::new(executor))
    }

    /// Runs `f` on the executor within the critical section `_cs`. `f` never reaches this executor
    /// again (none of the executor's methods does): the critical section excludes the other
    /// contexts (the step interrupt or the tasks, and the other core of dual-core boards), so its
    /// reference is the only one
    #[inline(always)]
    pub fn with<R>(&self, _cs: critical_section::CriticalSection<'_>, f: impl FnOnce(&mut StepPlanExecutor) -> R) -> R {
        // SAFETY: see above: in a critical section, and never nested
        f(unsafe { &mut *self.0.get() })
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "assert-motion", test))] {
        pub type FlushResult = hwa::math::TVector<u32>;
    }
    else {
        pub type FlushResult = ();
    }
}

impl SoftTimer {
    /// Creates a new instance of `SoftTimer`.
    ///
    /// This constructor initializes a `SoftTimer` with a `SoftTimerDriver`
    /// containing default values for its fields. The `SoftTimerDriver` is
    /// encapsulated within a `CsMutex` and `RefCell` to ensure safe concurrent
    /// access.
    ///
    /// The `SoftTimer` struct coordinates stepper motor operations and ensures
    /// synchronization using critical sections. The fields within the `SoftTimerDriver`
    /// include attributes for step planning, state, queue management, pulse counting,
    /// and driver configuration.
    ///
    /// # Return
    ///
    /// Returns an instance of `SoftTimer`.
    ///
    /// # Example
    ///
    /// ```
    /// // Creating a new SoftTimer instance
    /// let timer = SoftTimer::new();
    /// ```
    pub const fn new() -> Self {
        Self(ExecutorCell::new(StepPlanExecutor {
            state: StepPlannerExecutorState::Idle,
            queue: [StepPlan::VACANT; TIMER_SLOTS],
            head: 0,
            waker: WakerRegistration::new(),
            num_queued: 0,
            ticker: TickerState::Off,
            tail: 0,
            actuator: None,
            current_stepper_enable_flags: hwa::CoordSel::empty(),
            current_stepper_dir_fwd_flags: hwa::CoordSel::empty(),
            #[cfg(any(feature = "assert-motion", test))]
            pulses: hwa::math::TVector::new(),
            tool_outputs: ToolOutputsSlot::Vacant,
            applied_tools: hwa::controllers::ToolActions::NONE,
            watch_triggered: false,
            watch_steps: hwa::math::TVector::new(),
            laser_thousandths: 0,
            #[cfg(feature = "with-fan-layer")]
            fan_thousandths: 0,
            #[cfg(feature = "with-input-shaping")]
            tool_delay: ToolDelayLine::new(),
            #[cfg(feature = "with-input-shaping")]
            tool_delay_stamp_us: 0,
            #[cfg(any(feature = "step-engine-dma", test))]
            rendering: false,
            #[cfg(any(feature = "step-engine-dma", test))]
            render_outputs: RenderOutputs::new(),
            #[cfg(any(feature = "step-engine-dma", test))]
            render_at: [0; 4],
            #[cfg(any(feature = "step-engine-dma", test))]
            early_outputs: 0,
            #[cfg(any(feature = "step-engine-dma", test))]
            mode: StepMode::Idle,
            #[cfg(test)]
            headless: None,
        }))
    }

    /// Runs `f` on the executor, in a critical section (see [ExecutorCell::with])
    #[inline]
    pub(crate) fn with<R>(&self, f: impl FnOnce(&mut StepPlanExecutor) -> R) -> R {
        critical_section::with(|cs| self.0.with(cs, f))
    }

    /// Sets up the `SoftTimer` instance with a motion driver reference.
    ///
    /// This method configures the `SoftTimer` by associating it with a provided
    /// motion driver reference. It ensures that all subsequent operations can
    /// utilize the provided driver for managing stepper motor operations.
    ///
    /// The setup process is enclosed within a critical section to ensure safe
    /// concurrent access and modification of the internal state.
    ///
    /// # Parameters
    ///
    /// - `_mp`: A motion driver reference that the `SoftTimer` will use for its
    ///   operations.
    ///
    /// # Example
    ///
    /// ```
    /// let timer = SoftTimer::new();
    /// let motion_driver_ref = ...; // Provide a motion driver reference
    /// timer.setup(motion_driver_ref);
    /// ```
    pub fn setup(&self, _pins: hwa::controllers::StepActuatorController) {
        self.with(|r| {
            r.actuator.replace(_pins);
        })
    }

    /// Sets up the tool outputs the executor switches (see [hwa::controllers::ToolActions])
    pub fn setup_tools(&self, outputs: hwa::controllers::ToolOutputs) {
        self.with(|r| r.tool_outputs = ToolOutputsSlot::Set(outputs))
    }

    /// Applies tool actions right away, out of the step queue: when nothing is moving (the
    /// ticker is paused), or for the emergency paths
    pub fn apply_tools_now(&self, actions: &hwa::controllers::ToolActions) {
        if actions.is_empty() {
            return;
        }
        self.with(|r| r.apply_tools(actions))
    }

    /// The state of the tool outputs: every tool action applied so far
    pub fn applied_tools(&self) -> hwa::controllers::ToolActions {
        self.with(|r| r.applied_tools)
    }

    /// With input shaping, how long the head lags behind the commanded motion (µs, see
    /// `motion::InputShaper::tool_delay_us`): stamped on the plans queued from now on (their tool
    /// actions and laser power are applied that much later, see [ToolDelayLine]). Zero when the
    /// shaped motion is at rest
    #[cfg(feature = "with-input-shaping")]
    pub fn set_tool_delay_us(&self, delay_us: u32) {
        self.with(|r| r.tool_delay_stamp_us = delay_us.min(u16::MAX as u32) as u16)
    }

    /// Queues tool actions behind the plans already queued (see [StepPlan::marker])
    pub fn push_tools(
        &self,
        order_num: u32,
        actions: hwa::controllers::ToolActions,
    ) -> impl Future<Output = ()> + '_ {
        self.push_plan(StepPlan::marker(order_num, actions))
    }

    /// Starts a move of the motion driver (homing, probing): clears the end-stop trigger and the
    /// step counters of the watched plans (see [StepPlan::watched]). The queue must be empty
    pub fn begin_watch(&self) {
        self.with(|r| {
            r.watch_triggered = false;
            r.watch_steps = hwa::math::TVector::zero();
        })
    }

    /// Whether an end-stop of the watched plans triggered
    pub fn watch_triggered(&self) -> bool {
        self.with(|r| r.watch_triggered)
    }

    /// Whether steps are still queued or being executed (what [Self::flush] waits for): the
    /// motors may be moving
    #[cfg(test)]
    pub fn is_busy(&self) -> bool {
        self.with(|r| r.is_busy())
    }

    /// Ends a move of the motion driver, once flushed: whether an end-stop triggered, and the
    /// steps emitted per motor
    pub fn end_watch(&self) -> (bool, hwa::math::TVector<u32>) {
        self.with(|r| {
            (r.watch_triggered, r.watch_steps)
        })
    }

    /// Pushes a plan onto the internal queue, waiting for a free slot
    pub fn push_plan(&self, plan: StepPlan) -> impl Future<Output = ()> + '_ {
        poll_fn(move |cx| self.poll_push_plan(cx, &plan))
    }

    /// Polls a [`push_plan`](Self::push_plan): queues the plan when there is a free slot, or
    /// registers the waker and returns `Poll::Pending` while the queue is full.
    fn poll_push_plan(&self, cx: &mut Context<'_>, plan: &StepPlan) -> Poll<()> {
        self.with(|r| {
            // The slot at `tail` is free: the slots hold the window being executed and the ones
            // waiting, one more than the queue size
            let free = match r.num_queued as usize >= TIMER_QUEUE_SIZE {
                true => None,
                false => r.queue.get_mut(r.tail as usize),
            };
            let Some(slot) = free else {
                r.waker.register(cx.waker());
                return Poll::Pending;
            };
            hwa::trace!("u-segment queued at {}", r.tail);
            *slot = *plan;
            #[cfg(feature = "with-input-shaping")]
            {
                slot.tool_delay_us = r.tool_delay_stamp_us;
            }
            r.num_queued += 1;
            r.tail = if r.tail as usize + 1 == TIMER_SLOTS { 0 } else { r.tail + 1 };
            // The step engine renders it (the executor of the step ticker only)
            #[cfg(feature = "step-engine-dma")]
            if core::ptr::eq(self, &STEP_DRIVER) {
                r.kick();
            }
            // The ticker stopped for want of work: it starts again (the board's, for the executor
            // of the step ticker only), in this critical section, so that its stop and this start
            // never cross
            #[cfg(not(feature = "step-engine-dma"))]
            if r.ticker == TickerState::Idle {
                r.ticker = TickerState::Running;
                if core::ptr::eq(self, &STEP_DRIVER) {
                    super::motion_metrics::ticker_resumed();
                    <hwa::Contract as hwa::HwiContract>::resume_ticker();
                }
            }
            Poll::Ready(())
        })
    }

    /// Pushes a multi-timer segment onto the internal queue.
    ///
    /// This method enqueues a multi-timer segment, along with flags for stepper
    /// motor channel enablement and direction, into the `SoftTimer` queue. The
    /// `push` operation ensures that the stepper motor operations are managed
    /// in sequence with other queued segments.
    ///
    /// The method returns a future that resolves once the operation is completed.
    /// This allows asynchronous handling of the queueing process.
    ///
    /// # Parameters
    ///
    /// - `multi_timer`: The `MultiTimer` instance representing the segment to be queued.
    /// - `stepper_enable_flags`: Flags indicating which stepper motor channels are enabled.
    /// - `stepper_dir_fwd_flags`: Flags indicating the forward direction for the
    ///   stepper motor channels.
    /// - `speed_ratio`: The speed of the window relative to the programmed one, in thousandths
    ///   (laser dynamic power, see [StepPlan::speed_ratio]).
    /// - `fan_speed_ratio`: The speed of the window relative to the one of the full power of the
    ///   layer fan in dynamic mode, in thousandths (see [StepPlan::fan_speed_ratio]).
    ///
    /// # Example
    ///
    /// ```
    /// let timer = SoftTimer::new();
    /// // Define a multi-timer segment
    /// let multi_timer = ...;
    /// // Enable X channel and set forward direction for X channel
    /// let stepper_enable_flags = StepperChannel::X;
    /// let stepper_dir_fwd_flags = StepperChannel::X;
    /// let push_future = timer.push(multi_timer, stepper_enable_flags, stepper_dir_fwd_flags);
    /// ```
    ///
    /// # Returns
    ///
    /// A future that resolves to `()` once the segment has been successfully queued.
    pub fn push(
        &self,
        _order_num: u32,
        #[cfg(feature = "with-motion-broadcast")] delta: hwa::MotionDelta,
        multi_timer: MultiTimer,
        stepper_enable_flags: hwa::CoordSel,
        stepper_dir_fwd_flags: hwa::CoordSel,
        speed_ratio: Option<u16>,
        #[cfg(feature = "with-fan-layer")] fan_speed_ratio: u16,
    ) -> impl Future<Output = ()> + '_ {
        // Built once, not on every poll while the queue is full
        let mut plan = StepPlan::from(
            _order_num,
            #[cfg(feature = "with-motion-broadcast")]
            delta,
            multi_timer,
            stepper_enable_flags,
            stepper_dir_fwd_flags,
        );
        plan.speed_ratio = speed_ratio;
        #[cfg(feature = "with-fan-layer")]
        {
            plan.fan_speed_ratio = fan_speed_ratio;
        }
        self.push_plan(plan)
    }

    /// Polls a [`push`](Self::push): queues the plan when there is a free slot, or registers
    /// the waker and returns `Poll::Pending` while the queue is full.
    #[cfg(test)]
    fn poll_push(
        &self,
        cx: &mut Context<'_>,
        _order_num: u32,
        #[cfg(feature = "with-motion-broadcast")] delta: hwa::MotionDelta,
        multi_timer: MultiTimer,
        stepper_enable_flags: hwa::CoordSel,
        stepper_dir_fwd_flags: hwa::CoordSel,
    ) -> Poll<()> {
        self.poll_push_plan(
            cx,
            &StepPlan::from(
                _order_num,
                #[cfg(feature = "with-motion-broadcast")]
                delta,
                multi_timer,
                stepper_enable_flags,
                stepper_dir_fwd_flags,
            ),
        )
    }

    /// Flushes the internal state of the `SoftTimer`, ensuring all queued operations
    /// are completed before future operations commence.
    ///
    /// This method returns a future that will resolve to a `FlushResult`, which indicates
    /// whether the flush operation was successful. The flush operation is performed
    /// within a critical section to ensure safe concurrent access and modification of the
    /// internal state.
    ///
    /// # Returns
    ///
    /// A future that resolves to a `FlushResult` indicating the outcome of the flush operation.
    ///
    /// # Example
    ///
    /// ```
    /// let timer = SoftTimer::new();
    /// let flush_result = timer.flush().await;
    /// match flush_result {
    ///     FlushResult::Success => println!("Flush successful"),
    ///     FlushResult::Incomplete => println!("Flush incomplete"),
    /// }
    /// ```
    #[allow(unused)]
    pub fn flush(&self) -> impl Future<Output = FlushResult> + '_ {
        poll_fn(move |cx| self.poll_flush(cx))
    }

    /// Forgets the stepper enable and direction state applied so far, so that the next plan
    /// applies both again.
    ///
    /// It must be called whenever the drivers are enabled, disabled or redirected outside the
    /// executor (park, `M84`, emergency stop...). Otherwise a plan with the same flags as the
    /// previous one would skip enabling its drivers and step disabled ones.
    ///
    /// # Example
    ///
    /// ```
    /// let timer = SoftTimer::new();
    /// timer.reset();
    /// ```
    pub fn reset(&self) {
        self.with(|r| {
            r.current_stepper_enable_flags = hwa::CoordSel::UNSET;
            r.current_stepper_dir_fwd_flags = hwa::CoordSel::UNSET;
        });
    }

    /// Polls the current state of the `SoftTimer` to determine if the flush operation
    /// can be completed.
    ///
    /// This method checks the internal state to see if there are any pending queued
    /// operations. If there are, it registers the context's waker and returns
    /// `Poll::Pending`. If the queue is empty, it evaluates the flush operation result
    /// and returns it.
    ///
    /// The operation is performed within a critical section to ensure thread-safe
    /// access and modification of the internal state.
    ///
    /// # Arguments
    ///
    /// * `cx` - A mutable reference to the task's current context, used to register the waker.
    ///
    /// # Returns
    ///
    /// A `Poll` that resolves to `FlushResult` indicating the outcome of the flush operation.
    ///
    /// - `Poll::Pending`: Indicates that there are still queued operations.
    /// - `Poll::Ready(FlushResult)`: Indicates the result of the flush operation.
    fn poll_flush(&self, cx: &mut Context<'_>) -> Poll<FlushResult> {
        self.with(|r| {
            if r.is_busy() {
                r.waker.register(cx.waker());
                Poll::Pending
            } else {
                cfg_if::cfg_if! {
                    if #[cfg(any(feature = "assert-motion", test))] {
                        hwa::trace!("Pulses: {:?}", r.pulses);
                        let pulses = r.pulses;
                        r.pulses.set_coord(hwa::CoordSel::all_axis(), Some(0));
                        Poll::Ready(pulses)
                    }
                    else {
                        Poll::Ready(())
                    }
                }
            }
        })
    }
}

/// A global static instance of `SoftTimer` that is initialized and ready to be used.
///
/// This instance is designed for managing and scheduling timed operations,
/// particularly for controlling stepper motors. By using a static instance,
/// you can ensure that there is a single source of truth for the timer state,
/// reducing the complexity associated with managing multiple instances in
/// concurrent or asynchronous contexts.
///
/// # Main Usage
///
/// The `STEP_DRIVER` is primarily utilized by `task_stepper.rs` for coordinating
/// and handling stepper motor tasks. It ensures thread-safe operations by
/// enclosing critical sections within the defined methods:
///
/// ```rust
/// STEP_DRIVER.reset();
/// let result = STEP_DRIVER.flush().await;
/// match result {
///     FlushResult::Success => println!("Flush successful"),
///     FlushResult::Incomplete => println!("Flush incomplete"),
/// }
/// ```
///
/// By leveraging this static instance, `task_stepper.rs` can streamline timing
/// operations across different parts of your application, ensuring efficient
/// and synchronized stepper motor control.
pub static STEP_DRIVER: SoftTimer = SoftTimer::new();

/// Whether the step ticker runs (see [resume_ticker] and [pause_ticker])
static TICKER_RUNNING: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// Resumes the step ticker (the ISR feeding [STEP_DRIVER]). Where the board stops it when there is
/// nothing to step (`HwiContract::TICKER_STOPS_WHEN_IDLE`), its first tick finds the queue empty and
/// stops it until a plan is queued
pub fn resume_ticker() {
    TICKER_RUNNING.store(true, core::sync::atomic::Ordering::Release);
    // With the step engine the board's ticker only runs the watched plans: the plans queued go to
    // the engine, which hands those to it
    #[cfg(feature = "step-engine-dma")]
    STEP_DRIVER.with(|r| {
        r.ticker = TickerState::Running;
        r.kick();
    });
    #[cfg(not(feature = "step-engine-dma"))]
    if <hwa::Contract as hwa::HwiContract>::TICKER_STOPS_WHEN_IDLE {
        hwa::debug!("Ticker Resumed");
        // In the executor's critical section: the stop from the tick and this start never cross
        STEP_DRIVER.with(|r| {
            r.ticker = TickerState::Running;
            super::motion_metrics::ticker_resumed();
            <hwa::Contract as hwa::HwiContract>::resume_ticker();
        });
    } else {
        super::motion_metrics::ticker_resumed();
        <hwa::Contract as hwa::HwiContract>::resume_ticker();
    }
}

/// Pauses the step ticker. Only once [STEP_DRIVER] is flushed: the queued plans would wait
pub fn pause_ticker() {
    TICKER_RUNNING.store(false, core::sync::atomic::Ordering::Release);
    // With the step engine: the board's ticker, if it ran the watched plans (flushed: nothing left)
    #[cfg(feature = "step-engine-dma")]
    STEP_DRIVER.with(|r| {
        r.ticker = TickerState::Off;
        if r.mode == StepMode::Tick {
            r.mode = StepMode::Idle;
            super::motion_metrics::ticker_paused(false);
            <hwa::Contract as hwa::HwiContract>::pause_ticker();
        }
    });
    #[cfg(not(feature = "step-engine-dma"))]
    if <hwa::Contract as hwa::HwiContract>::TICKER_STOPS_WHEN_IDLE {
        hwa::debug!("Ticker Paused");
        STEP_DRIVER.with(|r| {
            r.ticker = TickerState::Off;
            super::motion_metrics::ticker_paused(false);
            <hwa::Contract as hwa::HwiContract>::pause_ticker();
        });
    } else {
        // Before the board's pause, which may log: that time is not the ticker's
        super::motion_metrics::ticker_paused(false);
        <hwa::Contract as hwa::HwiContract>::pause_ticker();
    }
}

/// Whether the step ticker runs, as left by [resume_ticker] and [pause_ticker]
pub fn ticker_running() -> bool {
    TICKER_RUNNING.load(core::sync::atomic::Ordering::Acquire)
}

/// Executes a tick operation for the `STEP_DRIVER` static instance.
///
/// This function is marked as `#[no_mangle]` to ensure its symbol name
/// remains unchanged during the compilation process, making it accessible
/// from external code. It is called by the MCU's SysTick interrupt handler
/// to manage timing operations for the `STEP_DRIVER`.
///
/// The function operates within a critical section to safely access and
/// modify the internal state of the `STEP_DRIVER`, handling stepper motor
/// control signals.
///
/// # Features
///
/// - If the `debug-signals` feature is enabled, this function will **change
///   the purpose** of X and Y direction pins to measure stepping timings latency.
///   Convention is:
///     * X_DIR is HIGH at ISR START.
///     * X_DIR is LOW at ISR COMPLETION.
///     * Y_DIR is HIGH at ISR activity START
///     * Y_DIR is LOW at ISR activity COMPLETION
///   Expectation is that:
///     * X_DIR shall always be constant at [hwa::HwiContract::STEP_PLANNER_CLOCK_FREQUENCY] Hz with no delay
///     * When there is step activity:
///       * Y_DIR shall be HIGH with no relevant delay with previous X_DIR HIGH.
///       * Y_DIR shall become LOW the sooner, the better.
///
/// # Safety
///
/// This function uses critical sections to ensure thread-safe access to the
/// `STEP_DRIVER`'s internal state. Critical sections prevent race conditions
/// and ensure that modifications to shared resources are safely managed.
///
/// # Panics
///
/// This function is expected to handle failure scenarios gracefully, such as
/// being unable to lock the driver instance, and does so by guarding the code
/// with `cfg` blocks and `match` constructs to handle different states.
///
/// # Example
///
/// ```rust
/// extern "Rust" fn do_tick();
/// do_tick();
/// ```
///
#[unsafe(no_mangle)]
#[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
pub extern "Rust" fn do_tick() {
    // The cycles since the tick fired (`motion-metrics`): the first thing, before the critical
    // section. Without the feature, a constant
    let _entry = super::motion_metrics::isr_entry_cycles();
    critical_section::with(|cs| STEP_DRIVER.0.with(cs, |step_driver| {
        // With the step engine the ticker only runs the watched plans: nothing for a late tick
        // after it handed them back
        #[cfg(feature = "step-engine-dma")]
        if step_driver.mode != StepMode::Tick {
            return;
        }
        cfg_if::cfg_if! {
            if #[cfg(feature = "debug-signals")] {
                match &step_driver.actuator {
                    None => {}
                    Some(pins) => {
                        pins.set_forward_direction(hwa::CoordSel::X, hwa::CoordSel::X)
                    }
                }
            }
        }
        let ticker = step_driver.ticker;
        let _stepped = step_driver.on_interrupt();
        super::motion_metrics::isr_tick(cs, _entry, _stepped);
        // Nothing more to step: the executor stopped the ticker (see `on_interrupt`)
        if step_driver.ticker != ticker {
            super::motion_metrics::ticker_paused(true);
            <hwa::Contract as hwa::HwiContract>::pause_ticker();
            #[cfg(feature = "step-engine-dma")]
            {
                step_driver.mode = StepMode::Idle;
            }
        }
        // The watched plans are over, not the plans: back to the step engine, at this boundary
        #[cfg(feature = "step-engine-dma")]
        if step_driver.mode == StepMode::Tick
            && step_driver.state == StepPlannerExecutorState::Idle
            && step_driver.num_queued > 0
            && !step_driver.next_is_watched()
        {
            super::motion_metrics::ticker_paused(false);
            <hwa::Contract as hwa::HwiContract>::pause_ticker();
            step_driver.mode = StepMode::Engine;
            super::engine_pend();
        }
        cfg_if::cfg_if! {
            if #[cfg(feature = "debug-signals")] {
                match &step_driver.actuator {
                    None => {}
                    Some(pins) => {
                        pins.set_forward_direction(hwa::CoordSel::empty(), hwa::CoordSel::X)
                    }
                }
            }
        }
    }));
}

#[cfg(test)]
mod executor_tests;
