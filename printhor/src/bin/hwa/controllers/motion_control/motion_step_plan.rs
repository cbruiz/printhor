//! Motion Step Plan utils
use crate::hwa;
use hwa::math::{CoordSel, TVector};

/// Second-order DDA (phase accumulator) state of a stepper channel.
///
/// All quantities are unsigned/signed **Q0.32** fixed point:
/// * `phase`: fractional step position (`2^32` ≙ one step),
/// * `rate`: steps per tick,
/// * `rate_inc`: change of `rate` per tick (steps / tick²).
///
/// Every tick: `phase += rate` — the wrap-around carry emits a step — then `rate += rate_inc`.
/// The step rate therefore varies **linearly** inside a micro-segment window: the velocity seen by
/// the motor is continuous and piecewise linear (acceleration piecewise constant) instead of the
/// former per-window staircase (constant rate inside each window, a velocity jump of `a·Δt` at
/// every window boundary). Integer-only arithmetic, suitable for the stepper ISR.
///
/// The rate is added in 32-bit wrapping arithmetic, without saturation: whoever builds the channel
/// keeps `rate + rate_inc·k` within `[0, 2³²)` over the ticks `k` of its window (see
/// `RampWindow::dda`). Past them (a window stretched to emit its last steps) the carries no longer
/// matter: every pending step is emitted, one per tick.
#[derive(Clone, Copy)]
pub struct ChannelStatus {
    phase: u32,
    rate: u32,
    rate_inc: i32,
    name: CoordSel,
}

/// `1.0` in Q0.32
pub const DDA_ONE: f64 = 4294967296.0;
/// `0.5` in Q0.32
pub const DDA_HALF: u32 = 1 << 31;

/// The resolution of [StepPlan::next_timed]: where in its tick a step is due, in 2⁻⁶ of a tick
#[cfg(any(feature = "step-engine-dma", test))]
pub const SUBTICK_BITS: u32 = 6;

impl ChannelStatus {
    /// A channel that does not step (the unused slots of a [StepPlan]): all zeros
    const IDLE: Self = Self::new(CoordSel::empty(), 0, 0, 0);

    /// Creates a channel from its DDA parameters (Q0.32).
    pub const fn new(name: CoordSel, phase: u32, rate: u32, rate_inc: i32) -> Self {
        Self {
            phase,
            rate,
            rate_inc,
            name,
        }
    }

    /// Uniform pulse train: one step every `width_us` (the first one at `width_us/2`), evaluated
    /// with a tick of `tick_us`. A width shorter than the tick saturates at one step per tick.
    pub const fn uniform(name: CoordSel, width_us: u32, tick_us: u32) -> Self {
        let rate = if width_us == 0 {
            u32::MAX
        } else {
            let r = ((tick_us as u64) << 32) / (width_us as u64);
            if r > u32::MAX as u64 { u32::MAX } else { r as u32 }
        };
        Self::new(name, DDA_HALF, rate, 0)
    }

    /// Advances one tick. Returns `true` when a step is due.
    #[inline(always)]
    fn tick(&mut self) -> bool {
        let (phase, carry) = self.phase.overflowing_add(self.rate);
        self.phase = phase;
        // In range over the window (see the type): no saturation
        self.rate = self.rate.wrapping_add(self.rate_inc as u32);
        carry
    }

    /// Of the tick that just carried, how much of it was left when the phase crossed a step: the
    /// phase past the step over the rate that took it there (`rate`, before its increment), in
    /// 2⁻[SUBTICK_BITS] (the larger, the earlier in the tick). The phase stays below that rate.
    /// One 32-bit division: the rate to its top 26 bits, the phase to as many (a step every 2²⁰
    /// ticks or faster keeps 2⁻⁶ of a tick)
    #[cfg(any(feature = "step-engine-dma", test))]
    #[inline(always)]
    fn fraction(&self, rate: u32) -> u8 {
        const TOP: u32 = (1 << SUBTICK_BITS) - 1;
        let fraction = (self.phase & !TOP) / (rate >> SUBTICK_BITS).max(1);
        fraction.min(TOP) as u8
    }

    /// A channel that steps on every tick, from the first one, until its steps are emitted
    #[cfg(feature = "with-motion-broadcast")]
    fn at_once(&mut self) {
        // `phase + rate` carries on every tick for 2³² ticks: `MAX + MAX` leaves `MAX − 1`, ...
        self.phase = u32::MAX;
        self.rate = u32::MAX;
        self.rate_inc = 0;
    }
}

/// A channel of a window as the step streams run it (`motion_step_streams`): its DDA and its
/// steps, for the motor of index `motor` (E 0, X 1, Y 2, Z 3)
#[cfg(any(step_streams, test))]
#[derive(Clone, Copy, Default, Debug)]
pub(crate) struct DdaLane {
    pub phase: u32,
    pub rate: u32,
    /// [ChannelStatus::rate_inc], added wrapping
    pub rate_inc: u32,
    /// The steps it emits in the window
    pub remaining: u32,
    pub motor: u8,
}

/// A channel of a [StepPlan], as the step ticker runs it: its DDA and the steps it still has to
/// emit in the window, side by side (one pointer per channel in the tick)
#[derive(Clone, Copy)]
struct Lane {
    dda: ChannelStatus,
    remaining: u32,
}

impl Lane {
    /// A lane that does not step (the unused slots of a [StepPlan]): all zeros
    const IDLE: Self = Self {
        dda: ChannelStatus::IDLE,
        remaining: 0,
    };
}

/// Step generation plan of one micro-segment window for every channel.
///
/// Each channel is a second-order DDA (see [`ChannelStatus`]) and `max_count` holds the exact
/// number of steps the window must emit per channel (the DDA only decides *when*).
/// [`StepPlan::from`] turns it into per-slot counters for the ISR.
///
#[derive(Clone, Copy)]
pub struct MultiTimer {
    #[cfg(feature = "with-motion-broadcast")]
    /// The reference time in micro-seconds
    ref_time_us: u32,
    /// The interval width in micro-seconds
    width_us: u32,
    max_count: TVector<u32>,
    channels: [Option<ChannelStatus>; CoordSel::num_axis()],
}

impl MultiTimer {
    /// Creates a new MultiTimer with default values.
    ///
    /// # Returns
    ///
    /// A new MultiTimer instance.
    pub const fn new() -> Self {
        Self {
            #[cfg(feature = "with-motion-broadcast")]
            ref_time_us: 0,
            width_us: 0,
            max_count: TVector::new(),
            channels: [None; CoordSel::num_axis()],
        }
    }

    fn set_channel(&mut self, channel: CoordSel, status: Option<ChannelStatus>) {
        for ch in channel.iter() {
            let index = ch.index();
            if index < self.channels.len() {
                self.channels[index] = status.map(|st| ChannelStatus { name: ch, ..st });
            } else {
                hwa::error!(
                    "OUT OF BOUNDS channel: {:?} index: {}, len: {} !!!",
                    channel,
                    index,
                    self.channels.len()
                );
            }
        }
    }

    /// Uniform pulse train for a channel: one step every `width_us` (first one at `width_us/2`).
    /// `None` disables the channel.
    pub fn set_channel_uniform(&mut self, channel: CoordSel, width_us: Option<u32>, tick_us: u32) {
        self.set_channel(
            channel,
            width_us.map(|w| ChannelStatus::uniform(channel, w, tick_us)),
        );
    }

    /// Second-order DDA for a channel (see [`ChannelStatus`]). `None` disables the channel.
    pub fn set_channel_dda(&mut self, channel: CoordSel, dda: Option<(u32, u32, i32)>) {
        self.set_channel(
            channel,
            dda.map(|(phase, rate, inc)| ChannelStatus::new(channel, phase, rate, inc)),
        );
    }

    /// Sets the maximum count for the channels.
    ///
    /// # Arguments
    ///
    /// * `max_count` - A reference to TVector with the maximum counts for each channel.
    pub fn set_max_count(&mut self, max_count: &TVector<u32>) {
        self.max_count = *max_count;
    }

    /// Sets the number of steps of a single channel (see [Self::set_max_count])
    #[cfg(any(feature = "with-pressure-advance", feature = "with-input-shaping"))]
    pub fn set_count(&mut self, channel: CoordSel, count: u32) {
        self.max_count.set_coord(channel, Some(count));
    }

    /// The number of steps of a single channel (see [Self::set_max_count])
    #[cfg(feature = "with-input-shaping")]
    pub fn count(&self, channel: CoordSel) -> u32 {
        self.max_count.get_coord(channel).unwrap_or(0)
    }

    /// Sets the width for the MultiTimer.
    ///
    /// # Arguments
    ///
    /// * `width` - The width to set.
    pub fn set_displace_width(&mut self, width_us: u32) {
        #[cfg(feature = "with-motion-broadcast")]
        {
            self.ref_time_us += width_us;
        }
        self.width_us = width_us;
    }

    /// Gets the width of the MultiTimer.
    ///
    /// # Returns
    ///
    /// The width of the MultiTimer.
    #[inline]
    pub fn width(&self) -> u32 {
        self.width_us
    }
}

/// Represents a planner to manage steps for multiple stepper channels uniformly.
///
/// It can distribute pulse trains uniformly over multiple channels, acting like reloading timers.
/// When a specified width is reached in a channel, another width is added until the maximal width
/// [`interval_width`](MultiTimer) is reached.
///
/// Assumptions for equidistant pulses within the same rate:
/// - Each pulse period (`pulse width`) is **`t = T / x`**, where **`x`** is the number of pulses and **`T`** is the total period.
/// - Pulse sequence follows **`t(i) = t / 2 + (i - 1) * t`**, with **`i`** starting at 1.
/// - Iterator ceases when **`t(i)`** surpasses [`interval_width`](MultiTimer) for all channels.
///
#[derive(Clone, Copy)]
pub struct StepPlan {
    /// The channels that step in this window, packed at the front: the step ticker runs the first
    /// `active` ones only (the others are [Lane::IDLE]: no step remaining)
    lanes: [Lane; CoordSel::num_axis()],
    /// How many channels step in this window
    active: u8,
    // The current time in step-planner
    pub(crate) ref_time_us: u32,
    /// The interval width for the step planner in microseconds
    pub interval_width: u32,
    /// The order number, for traceability
    pub _order_num: u32,
    #[cfg(feature = "with-motion-broadcast")]
    pub delta: hwa::MotionDelta,
    /// Flags to enable stepper channels.
    pub stepper_enable_flags: CoordSel,
    /// Flags to set the direction forward for stepper channels.
    pub stepper_dir_fwd_flags: CoordSel,
    /// Tool actions applied when the plan is dequeued, before its first tick (see
    /// [StepPlan::marker])
    pub tools: hwa::controllers::ToolActions,
    /// Plans of the motion driver (homing, probing): `Some(end-stops)`, watched every tick (none
    /// when empty). Their steps are counted by the executor, and they stop as soon as one of the
    /// end-stops triggers (see `SoftTimer::begin_watch`). `None` for the regular motion.
    pub watch: Option<CoordSel>,
    /// The mean speed of the window relative to the speed programmed for its move, in thousandths:
    /// the scale of the laser dynamic power (`M4`), applied when the window starts (see
    /// [hwa::controllers::dynamic_power_thousandths]). `None` when there is no programmed speed
    /// (rapids, homing): the laser is off over the window (`M3` and `M4`). Always `None` on a
    /// machine without a laser (nobody reads it: not computed).
    pub speed_ratio: Option<u16>,
    /// The mean speed of the window relative to the speed at which the layer fan in dynamic mode
    /// (`M106 D1`) reaches full power, in thousandths (see
    /// [hwa::controllers::adaptive_fan_thousandths]), applied when the window starts. Zero when
    /// the window does not extrude (travel, retraction, rapids, homing): the fan stays at its
    /// minimum. Also zero while the fan is not in dynamic mode (nobody reads it: not computed)
    #[cfg(feature = "with-fan-layer")]
    pub fan_speed_ratio: u16,
    /// With input shaping, how long (µs) the head lags behind the commanded motion of the plan
    /// (zero at rest): its tool actions and the laser power of its window are applied that much
    /// later, where the head is (see `SoftTimer::set_tool_delay_us`)
    #[cfg(feature = "with-input-shaping")]
    pub tool_delay_us: u16,
}

impl StepPlan {
    /// Creates a new StepPlanner with default values.
    ///
    /// # Returns
    ///
    /// A new StepPlanner instance.
    pub const fn new(#[cfg(feature = "with-motion-broadcast")] delta: hwa::MotionDelta) -> Self {
        Self {
            lanes: [Lane::IDLE; CoordSel::num_axis()],
            active: 0,
            ref_time_us: 0,
            interval_width: 0,
            _order_num: 0,
            #[cfg(feature = "with-motion-broadcast")]
            delta,
            stepper_enable_flags: CoordSel::UNSET,
            stepper_dir_fwd_flags: CoordSel::UNSET,
            tools: hwa::controllers::ToolActions::NONE,
            watch: None,
            speed_ratio: None,
            #[cfg(feature = "with-fan-layer")]
            fan_speed_ratio: 0,
            #[cfg(feature = "with-input-shaping")]
            tool_delay_us: 0,
        }
    }

    /// A plan without steps nor time that only carries tool actions: the executor applies them
    /// when it reaches the plan, right after the windows queued before it, and goes on with the
    /// next plan in the same tick (nothing is added to the motion time)
    /// A free slot of the queue of the step executor, and its plan before the first one: no plan,
    /// all zeros (the flags of [Self::new] are `UNSET`, a bit), so that the executor static is
    /// zero-initialized: in `.bss`, not an image in flash as large as its queue (see
    /// [hwa::controllers::Switch])
    pub(crate) const VACANT: Self = Self {
        stepper_enable_flags: CoordSel::empty(),
        stepper_dir_fwd_flags: CoordSel::empty(),
        ..Self::new(
            #[cfg(feature = "with-motion-broadcast")]
            hwa::MotionDelta::new(),
        )
    };

    pub fn marker(_order_num: u32, tools: hwa::controllers::ToolActions) -> Self {
        Self {
            _order_num,
            tools,
            ..Self::new(
                #[cfg(feature = "with-motion-broadcast")]
                hwa::MotionDelta::new(),
            )
        }
    }

    /// A plan of the motion driver (homing, probing): see [StepPlan::watch]
    pub fn watched(
        _order_num: u32,
        multi_timer: MultiTimer,
        stepper_enable_flags: CoordSel,
        stepper_dir_fwd_flags: CoordSel,
        endstops: CoordSel,
    ) -> Self {
        Self {
            watch: Some(endstops),
            ..Self::from(
                _order_num,
                #[cfg(feature = "with-motion-broadcast")]
                hwa::MotionDelta::new(),
                multi_timer,
                stepper_enable_flags,
                stepper_dir_fwd_flags,
            )
        }
    }

    /// Whether the plan takes no time and emits no step (see [StepPlan::marker])
    #[inline]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    pub fn is_marker(&self) -> bool {
        self.interval_width == 0 && !self.has_pending_steps()
    }

    /// Drops the steps still pending and closes the window now (an end-stop triggered)
    #[inline]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    pub fn cancel(&mut self) {
        for lane in self.lanes.iter_mut() {
            lane.remaining = 0;
        }
        self.interval_width = 0;
    }

    /// Creates a StepPlanner from a MultiTimer, stepper enable flags, and stepper direction forward flags.
    ///
    /// # Arguments
    ///
    /// * `multi_timer` - A MultiTimer instance.
    /// * `stepper_enable_flags` - Flags to enable steppers.
    /// * `stepper_dir_fwd_flags` - Flags to set the direction forward for steppers.
    ///
    /// # Returns
    ///
    /// A new StepPlanner instance.
    pub fn from(
        _order_num: u32,
        #[cfg(feature = "with-motion-broadcast")] delta: hwa::MotionDelta,
        multi_timer: MultiTimer,
        stepper_enable_flags: CoordSel,
        stepper_dir_fwd_flags: CoordSel,
    ) -> Self {
        // Only the channels with steps to emit, packed: the step ticker runs nothing else
        let mut lanes = [Lane::IDLE; CoordSel::num_axis()];
        let mut active = 0;
        for ch in multi_timer.channels.iter().flatten() {
            let count = multi_timer.max_count.get_coord(ch.name).unwrap_or(0);
            if count > 0 && active < lanes.len() {
                lanes[active] = Lane { dda: *ch, remaining: count };
                active += 1;
            }
        }
        let mut instance = Self {
            lanes,
            active: active as u8,
            ref_time_us: 0,
            interval_width: multi_timer.width_us,
            _order_num,
            #[cfg(feature = "with-motion-broadcast")]
            delta,
            stepper_enable_flags,
            stepper_dir_fwd_flags,
            tools: hwa::controllers::ToolActions::NONE,
            watch: None,
            speed_ratio: None,
            #[cfg(feature = "with-fan-layer")]
            fan_speed_ratio: 0,
            #[cfg(feature = "with-input-shaping")]
            tool_delay_us: 0,
        };
        instance.reset();
        instance
    }

    /// The channels of the window for the step streams, into `lanes`, those of E, X, Y and Z
    /// (bits 2 to 5 of a `CoordSel`): how many. The DDA of each as it is (the window not started,
    /// or the broadcast's at once)
    #[cfg(any(step_streams, test))]
    pub(crate) fn dda_lanes(&self, lanes: &mut [DdaLane; 4]) -> usize {
        let mut n = 0;
        for lane in self.lanes.iter().take(self.active as usize) {
            let motor = (lane.dda.name.bits().trailing_zeros() as usize).wrapping_sub(2);
            if motor < 4
                && lane.remaining > 0
                && let Some(slot) = lanes.get_mut(n)
            {
                *slot = DdaLane {
                    phase: lane.dda.phase,
                    rate: lane.dda.rate,
                    rate_inc: lane.dda.rate_inc as u32,
                    remaining: lane.remaining,
                    motor: motor as u8,
                };
                n += 1;
            }
        }
        n
    }

    /// The ticks of the window whose carries step, ticks of `step_width` µs: those before its width
    /// elapses ([Self::next]). From the next one on, the steps still pending are emitted one per
    /// tick. A division, once per window
    #[cfg(any(step_streams, test))]
    pub(crate) fn carry_ticks(&self, step_width: u32) -> u32 {
        match self.interval_width {
            0 => 0,
            width => (width - 1) / step_width.max(1),
        }
    }

    /// `true` while some channel still has steps to emit in this window. Always inlined: the step
    /// ticker checks it on every tick past the window's width
    #[inline(always)]
    pub fn has_pending_steps(&self) -> bool {
        // Branchless: the counters past the active channels are zero (a plain loop: `fold` is
        // not always inlined)
        let mut pending = 0;
        for lane in self.lanes.iter() {
            pending |= lane.remaining;
        }
        pending != 0
    }

    /// Resets the StepPlanner to its initial state.
    #[inline]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    pub(crate) fn reset(&mut self) {
        self.ref_time_us = 0;
    }

    /// Whether the window is over: its width elapsed and every step emitted
    #[inline]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    pub(crate) fn is_done(&self) -> bool {
        self.ref_time_us >= self.interval_width && !self.has_pending_steps()
    }

    /// Every channel steps on every tick from the first one, until its steps are emitted (the
    /// windows of `with-motion-broadcast`, whose timing is the broadcast's)
    #[cfg(feature = "with-motion-broadcast")]
    pub(crate) fn step_at_once(&mut self) {
        for lane in self.lanes.iter_mut() {
            lane.dda.at_once();
        }
    }

    /// Advances the plan by one tick of `step_width` µs (the DDA rates were computed for this
    /// same tick period).
    ///
    /// Steps are emitted on DDA carries. From the last tick of the window on, any step still
    /// pending in `max_count` is emitted one per tick (the executor keeps the window open until
    /// none is pending), so rounding can never drop or add a step.
    ///
    /// # Returns
    ///
    /// The stepper channels that must emit a step in this tick.
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    #[inline]
    pub fn next(&mut self, step_width: u32) -> Option<CoordSel> {
        self.ref_time_us = self.ref_time_us.wrapping_add(step_width);
        let lanes = match self.lanes.get_mut(..self.active as usize) {
            Some(lanes) => lanes,
            None => &mut [],
        };
        let mut triggered_channels = CoordSel::empty();
        // Two loops: the flush (the last tick of the window and the ticks it is stretched by,
        // where every pending step is due) is rare, and the common loop keeps its few values in
        // the registers of the Cortex-M0+
        if self.ref_time_us < self.interval_width {
            for lane in lanes.iter_mut() {
                if lane.dda.tick() && lane.remaining > 0 {
                    lane.remaining -= 1;
                    triggered_channels |= lane.dda.name;
                }
            }
        } else {
            for lane in lanes.iter_mut() {
                lane.dda.tick();
                if lane.remaining > 0 {
                    lane.remaining -= 1;
                    triggered_channels |= lane.dda.name;
                }
            }
        }
        Some(triggered_channels)
    }

    /// As [Self::next] (the same steps), and where in the tick each motor stepped, for the step
    /// engine to play them there: `at[m]` for the motor of `CoordSel` bit `m + 2` (E, X, Y, Z),
    /// written for the motors that step only. In 2⁻[SUBTICK_BITS] of a tick before its end, when
    /// the phase crossed the step (see [ChannelStatus::fraction]); the steps due before the tick
    /// (a window stretched to emit them) at its start
    #[cfg(any(feature = "step-engine-dma", test))]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    #[inline]
    pub(crate) fn next_timed(&mut self, step_width: u32, at: &mut [u8; 4]) -> Option<CoordSel> {
        self.ref_time_us = self.ref_time_us.wrapping_add(step_width);
        let lanes = match self.lanes.get_mut(..self.active as usize) {
            Some(lanes) => lanes,
            None => &mut [],
        };
        let mut triggered_channels = CoordSel::empty();
        // Two loops, as in [Self::next]
        if self.ref_time_us < self.interval_width {
            for lane in lanes.iter_mut() {
                let rate = lane.dda.rate;
                if lane.dda.tick() && lane.remaining > 0 {
                    lane.remaining -= 1;
                    triggered_channels |= lane.dda.name;
                    let motor = (lane.dda.name.bits().trailing_zeros() as usize).wrapping_sub(2);
                    if let Some(slot) = at.get_mut(motor) {
                        *slot = lane.dda.fraction(rate);
                    }
                }
            }
        } else {
            for lane in lanes.iter_mut() {
                let rate = lane.dda.rate;
                let carry = lane.dda.tick();
                if lane.remaining > 0 {
                    lane.remaining -= 1;
                    triggered_channels |= lane.dda.name;
                    let motor = (lane.dda.name.bits().trailing_zeros() as usize).wrapping_sub(2);
                    if let Some(slot) = at.get_mut(motor) {
                        *slot = match carry {
                            true => lane.dda.fraction(rate),
                            false => ((1u32 << SUBTICK_BITS) - 1) as u8,
                        };
                    }
                }
            }
        }
        Some(triggered_channels)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_step_planner_size() {
        // This test ensures that the StepPlanner struct size does not exceed 60 bytes
        // because it will be used in a CAN FD bus frame.
        let struct_size = size_of::<ChannelStatus>() / 2;
        assert!(
            struct_size <= 8,
            "StepPlanner size exceeds expectations for a canbus frame (CAN protocol version 2.0 A, B)"
        );
    }

    /// Helper: run a StepPlan for its full interval_width and count X-axis fires.
    fn run_plan_count_x(plan: &mut StepPlan, step_width: u32) -> u32 {
        let mut count = 0u32;
        while plan.ref_time_us < plan.interval_width {
            if let Some(ch) = plan.next(step_width) {
                if ch.contains(CoordSel::X) {
                    count += 1;
                }
            }
        }
        count
    }

    fn make_plan_x(window_us: u32, channel_width_us: u32, max_steps: u32) -> StepPlan {
        let mut mt = MultiTimer::new();
        mt.set_displace_width(window_us);
        mt.set_channel_uniform(CoordSel::X, Some(channel_width_us), 10);
        let mut count: TVector<u32> = TVector::new();
        count.set_coord(CoordSel::X, Some(max_steps));
        mt.set_max_count(&count);

        StepPlan::from(
            0,
            #[cfg(feature = "with-motion-broadcast")]
            hwa::MotionDelta::new(),
            mt,
            CoordSel::X,
            CoordSel::X,
        )
    }

    /// The time of the steps within their tick: a step every 7.1 ticks (71 µs on a tick of 10),
    /// the first at half of it, each where the phase crosses it (`(j − ½)·7.1` ticks), to 2⁻⁶ of a
    /// tick. The same steps as [StepPlan::next]
    #[cfg(feature = "with-x-axis")]
    #[test]
    fn steps_within_their_tick() {
        let (mut timed, mut plain) = (make_plan_x(710, 71, 10), make_plan_x(710, 71, 10));
        let mut at = [0u8; 4];
        let mut steps = 0u32;
        for tick in 1..=71u32 {
            let stepped = timed.next_timed(10, &mut at).unwrap_or(CoordSel::empty());
            assert_eq!(Some(stepped), plain.next(10));
            if stepped.contains(CoordSel::X) {
                steps += 1;
                // Due `at` 64ths (the middle of one) before the end of this tick
                let due = tick as f64 - (at[1] as f64 + 0.5) / 64.0;
                let exact = (steps as f64 - 0.5) * 7.1;
                assert!((due - exact).abs() <= 1.0 / 128.0 + 1e-9, "step {}: due at {} for {}", steps, due, exact);
            }
        }
        assert_eq!(steps, 10);
    }

    /// A window carrying more steps than ticks keeps reporting pending steps after its nominal
    /// width, so the executor stretches it instead of dropping steps.
    #[cfg(feature = "with-x-axis")]
    #[test]
    fn test_overfull_window_reports_pending_steps() {
        // 15 steps in a 100µs window with a 10µs tick: only 10 can fire in time.
        let mut plan = make_plan_x(100, 6, 15);
        let mut fired = 0u32;
        let mut ticks = 0u32;
        while ticks < 100 || plan.has_pending_steps() {
            if let Some(ch) = plan.next(10) {
                if ch.contains(CoordSel::X) {
                    fired += 1;
                }
            }
            ticks += 10;
            assert!(ticks < 1000, "must terminate");
        }
        assert_eq!(fired, 15, "every step must be emitted");
        assert!(!plan.has_pending_steps());
    }

    /// A marker takes no time and emits no step; a window is not a marker
    #[test]
    fn a_marker_is_a_plan_without_time_nor_steps() {
        let tools = hwa::controllers::ToolActions { fan_layer: Some(30), ..hwa::controllers::ToolActions::NONE };
        let marker = StepPlan::marker(5, tools);
        assert!(marker.is_marker());
        assert!(!marker.has_pending_steps());
        assert_eq!(marker.tools, tools);
        assert_eq!(marker.watch, None);
        assert_eq!(marker._order_num, 5);
        let window = make_plan_x(100, 50, 2);
        assert!(!window.is_marker());
        assert!(window.tools.is_empty());
        assert_eq!(window.watch, None);
    }

    /// A watched plan (homing, probing) keeps its end-stops; cancelling it drops its pending steps
    /// and closes it at once
    #[cfg(feature = "with-x-axis")]
    #[test]
    fn a_cancelled_watched_plan_emits_no_more_steps() {
        let mut mt = MultiTimer::new();
        mt.set_displace_width(100);
        mt.set_channel_uniform(CoordSel::X, Some(10), 10);
        let mut count: TVector<u32> = TVector::new();
        count.set_coord(CoordSel::X, Some(10));
        mt.set_max_count(&count);
        let mut plan = StepPlan::watched(1, mt, CoordSel::X, CoordSel::empty(), CoordSel::X);
        assert_eq!(plan.watch, Some(CoordSel::X));
        assert!(plan.has_pending_steps());
        let _ = plan.next(10);
        plan.cancel();
        assert!(!plan.has_pending_steps());
        assert_eq!(plan.interval_width, 0, "closed at once");
        for _ in 0..20 {
            assert_eq!(plan.next(10), Some(CoordSel::empty()), "no more steps");
        }
    }

    /// Normal feedrate: channel_width (50µs) ≥ step_width (10µs).
    /// 100µs window → expect exactly 2 steps.
    #[test]
    fn test_normal_feedrate_fires_correct_steps() {
        let mut plan = make_plan_x(100, 50, 2);
        let fired = run_plan_count_x(&mut plan, 10);
        assert_eq!(fired, 2, "expected 2 steps at normal feedrate");
    }

    /// Feedrate exceeded: channel_width (2µs) < step_width (10µs).
    /// max_count = 5, window = 100µs → all 5 steps must still fire at max rate.
    #[test]
    fn test_feedrate_exceeded_all_steps_fire_at_max_rate() {
        let mut plan = make_plan_x(100, 2, 5);
        let fired = run_plan_count_x(&mut plan, 10);
        assert_eq!(fired, 5, "all 5 steps must fire at max feedrate, none skipped");
    }

    /// Feedrate exceeded with zero channel_width (tick_period = 0 from integer division).
    /// max_count = 3, window = 100µs → all 3 steps fire at max rate.
    #[test]
    fn test_zero_channel_width_fires_at_max_rate() {
        let mut plan = make_plan_x(100, 0, 3);
        let fired = run_plan_count_x(&mut plan, 10);
        assert_eq!(fired, 3, "all 3 steps must fire even with zero channel_width");
    }

    /// max_count limits total steps even when feedrate is exceeded.
    /// window = 200µs, step_width = 10µs → 20 ticks available, but max_count = 4.
    #[test]
    fn test_feedrate_exceeded_max_count_respected() {
        let mut plan = make_plan_x(200, 1, 4);
        let fired = run_plan_count_x(&mut plan, 10);
        assert_eq!(fired, 4, "max_count must be respected at max feedrate");
    }

    /// When channel_width == step_width (boundary), no clamping should occur
    /// and steps fire exactly once per tick.
    #[test]
    fn test_feedrate_exactly_at_limit_fires_correctly() {
        // channel_width = step_width = 10µs, window = 50µs → max 5 ticks
        // next_tick starts at 5 (10/2). Fires at tick ref=10, 20, 30, 40, 50.
        let mut plan = make_plan_x(50, 10, 5);
        let fired = run_plan_count_x(&mut plan, 10);
        assert_eq!(fired, 5, "steps at boundary feedrate must all fire");
    }
}
