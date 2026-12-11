//! The renderer of the step engine against the step ticker: the same plans rendered by the ticker
//! (a tick at a time, [super::super::StepPlanExecutor::render_tick]) and played by a mock of the
//! hardware that decodes the ring as the board would ([TrainEncoder::decode]), with the BSRR encoder
//! (the MKS Robin Nano V3.1) in both step modes. The SKR Mini E3 V3 runs the step streams instead.
//!
//! The plans and the ticker's reference are shared with the tests of the step streams
//! (`motion_step_streams/stream_tests.rs`).
//!
//! Every test works on its own [SoftTimer] with no step actuator (`headless`: the outputs are
//! recorded instead of written): the global [super::super::STEP_DRIVER] and the traces of the
//! simulator belong to the integration scenarios running in the same test binary.
use super::*;
use crate::hwa::controllers::{CutterState, MultiTimer, StepPlan, ToolActions};
use crate::tasks::task_stepper::STEPPER_PLANNER_CLOCK_PERIOD_US;
use core::future::Future;
use core::task::{Context, Waker};
use hwa::CoordSel;
use hwa::math::TVector;
use hwa::step_engine::{BsrrEncoder, BsrrLayout, Ccr, EntryView, StepPulseMode, nibble_table};
use std::vec::Vec;

const LEN: usize = 32;

/// The MKS Robin Nano layout (the BSRR encoder): 168 MHz, a tick of 200 kHz; X and Y on one port,
/// Z on another, E on a third (and their DIR pins)
struct MksLike<const EDGE: bool>;

impl<const EDGE: bool> BsrrLayout for MksLike<EDGE> {
    const MODE: StepPulseMode = match EDGE {
        true => StepPulseMode::Edge,
        false => StepPulseMode::Pulsed,
    };
    const TICK_CLOCKS: u32 = 840;
    const PULSE_CLOCKS: u32 = 336;
    const EVENT_OFFSET: u32 = 400;
    const MIN_CLOCKS: u32 = 100;
    const DIR_HOLD_CLOCKS: u32 = 100;
    const DIR_SETUP_CLOCKS: u32 = 100;
    const LEAD_CLOCKS: u32 = 1700;
    const MASTER: [Ccr; 4] = [Ccr::Const(1), Ccr::Const(2), Ccr::Const(3), Ccr::Event];
    const PORT_CCR: &'static [usize] = &[0, 1, 2];
    const STEP_PINS: &'static [[u16; 16]] = &[
        nibble_table([-1, 3, 0, -1]),
        nibble_table([-1, -1, -1, 5]),
        nibble_table([6, -1, -1, -1]),
    ];
    const DIR_PINS: &'static [[u16; 16]] = &[
        nibble_table([-1, 2, -1, -1]),
        nibble_table([-1, -1, 9, 4]),
        nibble_table([3, -1, -1, -1]),
    ];
}

type Mks<const EDGE: bool> = BsrrEncoder<MksLike<EDGE>, LEN, 3>;

/// The MKS Robin Nano V3.1 as built (`board_stm32f4/step_engine.rs`, its defaults): the ports
/// written 84 clocks into an entry, 1 µs entries and DIR times, events 25 µs ahead (five ticks),
/// a ring of 256
struct MksBoard<const EDGE: bool>;

impl<const EDGE: bool> BsrrLayout for MksBoard<EDGE> {
    const MODE: StepPulseMode = MksLike::<EDGE>::MODE;
    const TICK_CLOCKS: u32 = 168_000_000 / 200_000;
    const PULSE_CLOCKS: u32 = 336;
    const EVENT_OFFSET: u32 = 168;
    const MIN_CLOCKS: u32 = 168;
    const DIR_HOLD_CLOCKS: u32 = 168;
    const DIR_SETUP_CLOCKS: u32 = 168;
    const LEAD_CLOCKS: u32 = 168_000_000 / 40_000;
    const MASTER: [Ccr; 4] = [Ccr::Event, Ccr::Const(84), Ccr::Const(84), Ccr::Const(84)];
    const PORT_CCR: &'static [usize] = &[1, 2, 3];
    const STEP_PINS: &'static [[u16; 16]] = MksLike::<EDGE>::STEP_PINS;
    const DIR_PINS: &'static [[u16; 16]] = MksLike::<EDGE>::DIR_PINS;
}

type MksBuilt<const EDGE: bool> = BsrrEncoder<MksBoard<EDGE>, 256, 3>;

/// The hardware: the ring and the entry playing (the harness plays it)
struct Mock<E: TrainEncoder> {
    ring: E::Ring,
    index: u32,
    playing: bool,
    starts: u32,
}

impl<E: TrainEncoder> StepEngineHw for Mock<E> {
    const NEW: Self = Self {
        ring: E::RING,
        index: 0,
        playing: false,
        starts: 0,
    };
    type Encoder = E;

    fn ring(&mut self) -> &mut E::Ring {
        &mut self.ring
    }

    fn start(&mut self) {
        self.index = 0;
        self.playing = true;
        self.starts += 1;
    }

    fn stop(&mut self) {
        self.playing = false;
    }

    fn active_index(&self) -> u32 {
        self.index % E::LEN as u32
    }

    fn pend() {}
}

/// The motors of `bits` (`CoordSel` bits) as indexes: E 0, X 1, Y 2, Z 3
pub(crate) fn motors(bits: u16) -> impl Iterator<Item = usize> {
    (0..4).filter(move |m| bits & (1 << (m + 2)) != 0)
}

/// The machine: the direction of each motor and its signed position
pub(crate) struct Head {
    forward: [bool; 4],
    position: [i64; 4],
}

impl Head {
    /// The DIR pins low: the motors wired the other way round go forward
    pub(crate) fn new() -> Self {
        let inverted = <hwa::Contract as hwa::HwiContract>::STEPPER_DIR_INVERTED.bits() as u16;
        Self {
            forward: core::array::from_fn(|m| inverted & (1 << (m + 2)) != 0),
            position: [0; 4],
        }
    }

    pub(crate) fn output(&mut self, output: &Output) {
        if let Output::Direction(forward, mask) = output {
            for m in motors(mask.bits() as u16) {
                self.forward[m] = forward.bits() as u16 & (1 << (m + 2)) != 0;
            }
        }
    }

    /// DIR pins written by the train (high: forward, but for the motors wired the other way round)
    fn pins(&mut self, mask: u16, high: u16) {
        let inverted = <hwa::Contract as hwa::HwiContract>::STEPPER_DIR_INVERTED.bits() as u16;
        for m in motors(mask) {
            self.forward[m] = (high ^ inverted) & (1 << (m + 2)) != 0;
        }
    }

    pub(crate) fn step(&mut self, bits: u16) -> [i64; 4] {
        for m in motors(bits) {
            self.position[m] += match self.forward[m] {
                true => 1,
                false => -1,
            };
        }
        self.position
    }
}

/// What was played: the steps (when, which motors, the positions after them) and the outputs.
/// The ticker's, also where in their tick its steps are due ([StepPlan::next_timed])
#[derive(Default)]
pub(crate) struct Played {
    pub(crate) steps: Vec<(u64, u16, [i64; 4])>,
    pub(crate) outputs: Vec<(u64, Output)>,
    pub(crate) at: Vec<[u8; 4]>,
}

/// An executor without an actuator, its drivers to be written by the first plan
pub(crate) fn new_timer() -> SoftTimer {
    let timer = SoftTimer::new();
    timer.reset();
    timer.with(|ex| {
        ex.headless = Some(Vec::new());
        ex.mode = StepMode::Engine;
        ex.ticker = TickerState::Running;
    });
    timer
}

/// The outputs written since the last call
pub(crate) fn written(timer: &SoftTimer) -> Vec<Output> {
    timer.with(|ex| ex.headless.as_mut().map(core::mem::take).unwrap_or_default())
}

/// Queues the plans the executor has room for
pub(crate) fn feed(timer: &SoftTimer, plans: &mut core::iter::Peekable<core::slice::Iter<'_, StepPlan>>) {
    let mut cx = Context::from_waker(Waker::noop());
    while let Some(plan) = plans.peek() {
        let mut push = core::pin::pin!(timer.push_plan(**plan));
        if push.as_mut().poll(&mut cx).is_pending() {
            break;
        }
        plans.next();
    }
}

/// A window of `ticks` ticks: uniform steps per motor (`(motor, steps)`), forward on `forward`
pub(crate) fn window(order: u32, ticks: u32, steps: &[(CoordSel, u32)], forward: CoordSel) -> StepPlan {
    let tick_us = STEPPER_PLANNER_CLOCK_PERIOD_US;
    let mut timer = MultiTimer::new();
    timer.set_displace_width(ticks * tick_us);
    let mut count: TVector<u32> = TVector::new();
    for (m, n) in steps {
        if *n > 0 {
            timer.set_channel_uniform(*m, Some(ticks * tick_us / n), tick_us);
            count.set_coord(*m, Some(*n));
        }
    }
    timer.set_max_count(&count);
    StepPlan::from(
        order,
        #[cfg(feature = "with-motion-broadcast")]
        hwa::MotionDelta::new(),
        timer,
        CoordSel::X | CoordSel::Y | CoordSel::Z,
        forward,
    )
}

/// Windows of every kind: a step per tick, several motors, the directions changing from a window
/// to the next, one motor, steps further apart than a timer period, none forward
pub(crate) fn motion() -> Vec<StepPlan> {
    let (x, y, z) = (CoordSel::X, CoordSel::Y, CoordSel::Z);
    let mut plans = Vec::new();
    let mut add = |ticks: u32, steps: &[(CoordSel, u32)], forward: CoordSel| {
        let order = plans.len() as u32;
        plans.push(window(order, ticks, steps, forward));
    };
    add(20, &[(x, 20)], x);
    add(20, &[(x, 20), (y, 10)], x | y);
    add(20, &[(x, 15), (y, 20)], y);
    add(30, &[(z, 7)], z);
    add(600, &[(x, 3)], x);
    add(10, &[(x, 10), (y, 10), (z, 10)], CoordSel::empty());
    add(40, &[(y, 13), (z, 29)], z);
    for k in 0..30u32 {
        let forward = if k % 2 == 0 { x | z } else { y };
        add(12 + k % 5, &[(x, 3 + k % 7), (y, (k * 5) % 11), (z, k % 3)], forward);
    }
    plans
}

/// A laser job: `M4` with the power of each window scaled by its speed, a rapid (off), `M3`, the
/// tools between the windows (markers)
pub(crate) fn laser_job() -> Vec<StepPlan> {
    let (x, y) = (CoordSel::X, CoordSel::Y);
    let tools = |cutter| ToolActions {
        cutter: Some(cutter),
        ..ToolActions::NONE
    };
    let mut plans = Vec::new();
    plans.push(StepPlan::marker(0, tools(CutterState::CounterClockwise(80))));
    for k in 0..12u32 {
        let mut plan = window(1 + k, 14, &[(x, 9 + k % 4), (y, k % 5)], if k < 6 { x } else { y });
        plan.speed_ratio = Some(400 + 50 * k as u16);
        plans.push(plan);
    }
    // A rapid: the laser off
    plans.push(window(13, 20, &[(x, 20)], CoordSel::empty()));
    plans.push(StepPlan::marker(14, tools(CutterState::Clockwise(50))));
    for k in 0..6u32 {
        let mut plan = window(15 + k, 16, &[(x, 5), (y, 7)], x | y);
        plan.speed_ratio = Some(1000);
        plans.push(plan);
    }
    plans.push(StepPlan::marker(21, tools(CutterState::CounterClockwise(30))));
    let mut plan = window(22, 30, &[(y, 12)], y);
    plan.speed_ratio = Some(700);
    plans.push(plan);
    plans
}

/// The step ticker: per tick, its outputs before the steps, the steps, its outputs after them.
/// Times in ticks
pub(crate) fn ticker(plans: &[StepPlan]) -> Played {
    let timer = new_timer();
    let mut queue = plans.iter().peekable();
    let (mut head, mut played) = (Head::new(), Played::default());
    let mut tick = 0u64;
    loop {
        feed(&timer, &mut queue);
        let (stepped, outputs, pre, at) = timer.with(|ex| {
            let stepped = ex.render_tick();
            let deferred = &ex.render_outputs;
            (stepped, deferred.outputs[..deferred.len as usize].to_vec(), deferred.pre as usize, ex.render_at)
        });
        for output in &outputs[..pre] {
            head.output(output);
            played.outputs.push((tick, *output));
        }
        if let Some(channels) = stepped {
            let bits = channels.bits() as u16 & MOTOR_BITS;
            if bits != 0 {
                played.steps.push((tick, bits, head.step(bits)));
                played.at.push(at);
            }
        }
        for output in &outputs[pre..] {
            head.output(output);
            played.outputs.push((tick, *output));
        }
        if stepped.is_none() && queue.peek().is_none() {
            return played;
        }
        tick += 1;
        assert!(tick < 1_000_000, "the ticker never ends");
    }
}

/// A run of the engine
struct Run {
    /// Times in timer clocks: the steps at the start of their entry, the outputs at their event
    played: Played,
    stats: EngineStats,
    starts: u32,
    /// The time added to the train: the periods stretched, the gaps (see [StepEngine::stretches])
    stretches: Vec<(u32, u32)>,
}

/// The engine playing `batches` of plans (the next one queued once the train stopped), its
/// refills skipped `starve` times from entry `starve_at` on (a late renderer)
fn engine<E: TrainEncoder>(batches: &[Vec<StepPlan>], starve_at: u32, starve: u32) -> Run {
    let timer = new_timer();
    let mut engine = std::boxed::Box::new(StepEngine::<Mock<E>>::new());
    let mut replay = E::Replay::default();
    let (mut head, mut played) = (Head::new(), Played::default());
    let mut batches = batches.iter();
    let no_plans: &[StepPlan] = &[];
    let mut queue = no_plans.iter().peekable();
    let (mut now, mut entries) = (0u64, 0u32);
    // The last event that wrote outputs while the train played
    let mut lead_from: Option<u64> = None;
    // The entry before the one playing ended without an event: the timers raised the flag of the
    // event all the same (at the overflow, see `NEVER`)
    let mut overflowed = false;
    loop {
        assert!(entries < 2_000_000, "the train never ends");
        if !engine.hw.playing {
            if queue.peek().is_none() {
                match batches.next() {
                    Some(batch) => queue = batch.iter().peekable(),
                    None if !timer.is_busy() => break,
                    None => {}
                }
            }
            feed(&timer, &mut queue);
            // The kick of the plans queued (`step-engine-dma`)
            timer.with(|ex| {
                if ex.has_work() {
                    ex.mode = StepMode::Engine;
                }
            });
            engine.irq(&timer, false);
            for output in written(&timer) {
                head.output(&output);
                played.outputs.push((now, output));
            }
            lead_from = None;
            assert!(engine.hw.playing || !timer.is_busy(), "plans queued and nothing to play");
            continue;
        }
        feed(&timer, &mut queue);
        let index = engine.hw.index;
        assert!(index <= engine.next.wrapping_add(1), "an entry played past the guard of the STOP");
        let view = E::decode(&mut replay, &engine.hw.ring, index);
        if view.dir_mask != 0 {
            head.pins(view.dir_mask, view.dir_high);
        }
        if view.steps != 0 {
            let at = now + view.step_at as u64;
            if let Some(event) = lead_from {
                assert!(
                    at >= event + E::LEAD_CLOCKS as u64,
                    "a step {} clocks after the event of its outputs", at - event
                );
            }
            played.steps.push((now, view.steps, head.step(view.steps)));
        }
        if entries == starve_at {
            engine.starve = starve;
        }
        entries += 1;
        // The interrupts in this entry: the flag of the one before (served after the first steps
        // of this one: the latency of the interrupt), and its own event
        let overflow = core::mem::take(&mut overflowed).then_some(view.step_at);
        let mut stopped = false;
        for at in [overflow, view.event_at].into_iter().flatten() {
            let starts = engine.hw.starts;
            engine.irq(&timer, true);
            let at = now + at as u64;
            let outputs = written(&timer);
            for output in &outputs {
                head.output(output);
                played.outputs.push((at, *output));
            }
            let restarted = engine.hw.starts != starts;
            lead_from = match (outputs.is_empty(), restarted) {
                (_, true) => None,
                (true, false) => lead_from,
                (false, false) => Some(at),
            };
            if restarted || !engine.hw.playing {
                // Stopped (and started again from entry 0), the writes of the entry done: the
                // STEP pins low, even in the middle of a pulse (no pin held high through the stall)
                assert_eq!(view.held, 0, "a train stopped with STEP pins high");
                now = at;
                stopped = true;
                break;
            }
        }
        if stopped {
            continue;
        }
        overflowed = view.event_at.is_none();
        now += view.clocks as u64;
        engine.hw.index += 1;
    }
    Run {
        played,
        stats: engine.stats,
        starts: engine.hw.starts,
        stretches: core::mem::take(&mut engine.stretches),
    }
}

/// Per motor, its positions after each of its steps, without their times: the steps of
/// different motors play together or apart as their times within the tick say
pub(crate) type Trajectory = [Vec<i64>; 4];

pub(crate) fn trajectory(played: &Played) -> Trajectory {
    let mut trajectory = Trajectory::default();
    for (_, bits, position) in &played.steps {
        for m in motors(*bits) {
            trajectory[m].push(position[m]);
        }
    }
    trajectory
}

/// Per motor, the times of its steps
pub(crate) fn step_times(played: &Played) -> [Vec<u64>; 4] {
    let mut times: [Vec<u64>; 4] = Default::default();
    for (t, bits, _) in &played.steps {
        for m in motors(*bits) {
            times[m].push(*t);
        }
    }
    times
}

/// The longest a step can be nudged off its time: the shortest period with a step (of every
/// motor, with a direction change)
fn nudge_bound<E: TrainEncoder>() -> u64 {
    let period = hwa::step_engine::Period {
        steps: MOTOR_BITS,
        clocks: 0,
        dir_high: 0,
        dir_mask: MOTOR_BITS,
    };
    E::NEW.min_clocks(&period) as u64
}

/// The outputs, without the directions where the train writes them
fn outputs<E: TrainEncoder>(played: &Played) -> Vec<Output> {
    played
        .outputs
        .iter()
        .map(|(_, output)| *output)
        .filter(|output| !(E::DIRECTIONS_IN_TRAIN && matches!(output, Output::Direction(..))))
        .collect()
}

/// Every step where the DDA of the ticker crossed it within its tick (a tick later: the lead-in
/// of the train), in the same direction, later by the periods stretched before it (an output
/// too close to it: `stretched`, whether there are). Off that time only the steps nudged (too
/// close to another motor's), by less than the shortest period with a step: far less than on the
/// ticks
fn same_steps<E: TrainEncoder>(plans: Vec<StepPlan>, stretched: bool) {
    let reference = ticker(&plans);
    let run = engine::<E>(&[plans], u32::MAX, 0);
    let tick = E::TICK_CLOCKS as u64;
    let mut expected: [Vec<(u64, u64)>; 4] = Default::default();
    for ((t, bits, _), at) in reference.steps.iter().zip(reference.at.iter()) {
        for m in motors(*bits) {
            let on_tick = (t + 1) * tick;
            expected[m].push((on_tick, on_tick + StepEngine::<Mock<E>>::sub_tick(at[m]) as u64));
        }
    }
    assert!(expected.iter().any(|times| !times.is_empty()));
    assert_eq!(trajectory(&run.played), trajectory(&reference));
    let late = |t: u64| -> u64 {
        run.stretches.iter().filter(|(end, _)| *end as u64 <= t).map(|(_, by)| *by as u64).sum()
    };
    let bound = nudge_bound::<E>();
    let (mut off, mut error, mut on_ticks) = (0, 0, 0);
    for (m, (played, expected)) in step_times(&run.played).iter().zip(expected.iter()).enumerate() {
        for (k, (t, (on_tick, e))) in played.iter().zip(expected.iter()).enumerate() {
            let t = t - late(*t);
            assert!(t.abs_diff(*e) < bound, "motor {} step {}: at {} for {}", m, k, t, e);
            off += (t != *e) as u32;
            error += t.abs_diff(*e);
            on_ticks += e - on_tick;
        }
    }
    assert!(off <= run.stats.nudged, "{} steps off their time, {} nudged", off, run.stats.nudged);
    assert!(8 * error < on_ticks, "{} clocks off in all, {} on the ticks", error, on_ticks);
    assert_eq!((run.stats.stretched > 0, run.stats.underruns, run.starts), (stretched, 0, 1));
    assert_eq!(outputs::<E>(&run.played), outputs::<E>(&reference));
}

/// One motor at a time, and no output between its steps: every step on its time
pub(crate) fn alone() -> Vec<StepPlan> {
    let x = CoordSel::X;
    [(20, 7), (50, 13), (40, 29), (90, 31), (600, 5), (30, 30)]
        .iter()
        .enumerate()
        .map(|(k, (ticks, steps))| window(k as u32, *ticks, &[(x, *steps)], x))
        .collect()
}

/// A motor alone: each step at the time the DDA crossed it, a fraction of a tick, not on the
/// ticks
fn exact_steps<E: TrainEncoder>() {
    let plans = alone();
    let reference = ticker(&plans);
    let run = engine::<E>(&[plans], u32::MAX, 0);
    let tick = E::TICK_CLOCKS as u64;
    let expected: Vec<u64> = reference
        .steps
        .iter()
        .zip(reference.at.iter())
        .map(|((t, _, _), at)| (t + 1) * tick + StepEngine::<Mock<E>>::sub_tick(at[1]) as u64)
        .collect();
    assert_eq!(step_times(&run.played)[1], expected);
    assert!(expected.iter().any(|t| t % tick != 0), "steps within the ticks");
    assert_eq!((run.stats.nudged, run.stats.stretched, run.stats.underruns), (0, 0, 0));
}

/// The directions in the train: nothing stretched
#[test]
fn the_bsrr_encoder_steps_as_the_ticker() {
    same_steps::<Mks<false>>(motion(), false);
    same_steps::<Mks<true>>(motion(), false);
    exact_steps::<Mks<false>>();
    exact_steps::<Mks<true>>();
}

/// The tools of a laser job: the same outputs in the same order and the same trajectory. Their
/// events from the steps of their tick to its outputs' offset after them (or applied before the
/// train starts), where nothing is stretched
fn same_tools<E: TrainEncoder>(stretched: bool) {
    let plans = laser_job();
    let reference = ticker(&plans);
    let run = engine::<E>(&[plans], u32::MAX, 0);
    assert_eq!(trajectory(&run.played), trajectory(&reference));
    assert_eq!(outputs::<E>(&run.played), outputs::<E>(&reference));
    assert!(
        reference.outputs.iter().any(|(_, o)| matches!(o, Output::Laser(p) if *p > 0)),
        "a laser job"
    );
    assert_eq!(run.stats.underruns, 0);
    assert_eq!(run.stats.stretched > 0, stretched);
    if !stretched {
        let tick = E::TICK_CLOCKS as i64;
        let late = (E::EVENT_OFFSET + E::LEAD_CLOCKS) as i64;
        let filter = |(_, o): &&(u64, Output)| !(E::DIRECTIONS_IN_TRAIN && matches!(o, Output::Direction(..)));
        for ((t, output), (k, _)) in run.played.outputs.iter().filter(filter).zip(reference.outputs.iter().filter(filter)) {
            let shift = *t as i64 - (*k as i64 + 1) * tick;
            assert!((-tick - late..=late).contains(&shift), "{:?} {} clocks from its tick", output, shift);
        }
    }
}

/// The lead of the events is longer than a tick of the MKS: the steps after a tool change wait
/// for it (stretched)
#[test]
fn the_bsrr_encoder_writes_the_tools_before_the_steps() {
    same_tools::<Mks<false>>(true);
    same_tools::<Mks<true>>(true);
}

/// The plans run dry and come back: the train stops at its STOP and starts again
#[test]
fn a_train_stops_and_starts_again() {
    fn check<E: TrainEncoder>() {
        let plans = motion();
        let (first, second) = plans.split_at(9);
        let reference = ticker(&plans);
        let run = engine::<E>(&[first.to_vec(), second.to_vec()], u32::MAX, 0);
        assert_eq!(trajectory(&run.played), trajectory(&reference));
        assert_eq!((run.starts, run.stats.underruns), (2, 0));
    }
    check::<Mks<false>>();
    check::<Mks<true>>();
}

/// A late renderer: the train reaches its STOP with steps left to play, and goes on from there
/// with nothing lost
#[test]
fn an_underrun_stalls_and_loses_nothing() {
    fn check<E: TrainEncoder>() {
        // Long enough to run dry whatever the planner's clock: on a coarse one (the quadruped's
        // 6 kHz) the steps of [motion] meet on the same ticks, too few entries to outlast the ring
        // of the board from entry `starve` on. An axis alone, a step per tick: an entry per step
        let x = CoordSel::X;
        let mut plans = motion();
        for _ in 0..(3 * E::LEN).div_ceil(40) {
            let order = plans.len() as u32;
            plans.push(window(order, 40, &[(x, 40)], x));
        }
        let reference = ticker(&plans);
        // Dry at several entries: after the head of a pulse (pulsed BSRR) among them. Its refills
        // skipped at more interrupts (one per entry: see `NEVER`) than the ring holds
        let starve = E::LEN as u32 + 8;
        for starve_at in starve..starve + 4 {
            let run = engine::<E>(&[plans.clone()], starve_at, starve);
            assert_eq!(trajectory(&run.played), trajectory(&reference));
            assert!(run.stats.underruns > 0, "the train must run dry");
            assert_eq!(run.starts, 1 + run.stats.underruns);
        }
    }
    check::<Mks<true>>();
    check::<Mks<false>>();
    check::<MksBuilt<false>>();
    check::<MksBuilt<true>>();
}

/// The board's layout as built: every step on its time (the MKS writes its directions in the
/// train: nothing stretched), a motor alone exactly, the trains stopping and starting again
#[test]
fn the_boards_as_built_step_as_the_ticker() {
    fn check<E: TrainEncoder>(stretched: bool) {
        same_steps::<E>(motion(), stretched);
        exact_steps::<E>();
        let plans = motion();
        let (first, second) = plans.split_at(9);
        let reference = ticker(&plans);
        let run = engine::<E>(&[first.to_vec(), second.to_vec()], u32::MAX, 0);
        assert_eq!(trajectory(&run.played), trajectory(&reference));
        assert_eq!((run.starts, run.stats.underruns), (2, 0), "{}", core::any::type_name::<E>());
    }
    check::<MksBuilt<false>>(false);
    check::<MksBuilt<true>>(false);
}

//#region "A slow interrupt"

thread_local! {
    /// The executor of a run with a slow interrupt ([slow_engine]): its outputs are taken as they
    /// are written
    static SLOW_TIMER: core::cell::Cell<*const SoftTimer> = const { core::cell::Cell::new(core::ptr::null()) };
    /// The time spent by the interrupt that the timers have not played yet (timer clocks)
    static CPU_DEBT: core::cell::Cell<u64> = const { core::cell::Cell::new(0) };
    /// The time of a tick rendered (timer clocks): a quiet tick of a run, a fraction of it
    static RENDER_COST: core::cell::Cell<u64> = const { core::cell::Cell::new(0) };
    /// The time the interrupt spent so far, played (timer clocks)
    static CPU_SPENT: core::cell::Cell<u64> = const { core::cell::Cell::new(0) };
    /// The longest interrupt of the run (timer clocks)
    static LONGEST_IRQ: core::cell::Cell<u64> = const { core::cell::Cell::new(0) };
}

/// The time of a write of the ring: an entry, or the STOP or its guard (timer clocks)
const WRITE_COST: u64 = 40;

/// The active index lags this long after an update: the DMA bursts that it counts
const BURST_LAG: u64 = 48;

/// A render of the engine's interrupt: `quiet` ticks of a run take [super::QUIET_PER_UNIT] times
/// less than a tick rendered, the last one (`last`) takes [RENDER_COST]
pub(super) fn spend_render(quiet: u32, last: bool) {
    let cost = RENDER_COST.with(|cost| cost.get());
    let spent = quiet as u64 * cost / super::QUIET_PER_UNIT as u64 + last as u64 * cost;
    CPU_DEBT.with(|debt| debt.set(debt.get() + spent));
}

const fn no_entry() -> EntryView {
    EntryView {
        clocks: 0,
        steps: 0,
        step_at: 0,
        dir_mask: 0,
        dir_high: 0,
        dir_at: 0,
        event_at: None,
        held: 0,
    }
}

/// The timer and its DMA as the board plays them, while the interrupt takes time
struct Player {
    playing: bool,
    starts: u32,
    /// The entries played since the train started: the one playing
    index: u32,
    now: u64,
    /// The start of the entry playing
    start: u64,
    /// The entry playing, and the next one: the burst at the start of an entry loads the next one
    /// into the preload registers, so an entry written later plays what the ring had
    current: EntryView,
    preload: EntryView,
    stepped: bool,
    evented: bool,
    /// The flag of the entry before, which ended without an event (the timers raise it at the
    /// overflow, see `NEVER`): the interrupt, after the first steps of the entry playing
    overflow: Option<u64>,
    /// An event while the interrupt ran: it runs again
    pending: bool,
    /// The compare flag: an event since the interrupt last cleared it
    flag: bool,
    in_irq: bool,
    head: Option<Head>,
    played: Played,
}

impl Player {
    const NEW: Self = Self {
        playing: false,
        starts: 0,
        index: 0,
        now: 0,
        start: 0,
        current: no_entry(),
        preload: no_entry(),
        stepped: false,
        evented: false,
        overflow: None,
        pending: false,
        flag: false,
        in_irq: false,
        head: None,
        played: Played {
            steps: Vec::new(),
            outputs: Vec::new(),
            at: Vec::new(),
        },
    };

    /// Entry `index` as it plays: decoded once, in the order the entries play (the pins of the
    /// ports, the BSRR encoder's steps and directions, follow them)
    fn load<E: TrainEncoder>(ring: &E::Ring, replay: &mut Option<E::Replay>, index: u32) -> EntryView {
        E::decode(replay.get_or_insert_with(Default::default), ring, index)
    }

    /// The entry loaded plays: its DIR pins (the BSRR encoder's, before any step of it)
    fn play(&mut self, entry: EntryView) {
        self.current = entry;
        if entry.dir_mask != 0
            && let Some(head) = self.head.as_mut()
        {
            head.pins(entry.dir_mask, entry.dir_high);
        }
    }

    /// The outputs written so far, now
    fn drain(&mut self) {
        let timer = SLOW_TIMER.with(|t| t.get());
        if timer.is_null() {
            return;
        }
        // SAFETY: set by `slow_engine` to its executor, which outlives the run
        for output in written(unsafe { &*timer }) {
            if let Some(head) = self.head.as_mut() {
                head.output(&output);
            }
            self.played.outputs.push((self.now, output));
        }
    }

    /// The outputs written, then the time the interrupt spent played
    fn catch_up<E: TrainEncoder>(&mut self, ring: &E::Ring, replay: &mut Option<E::Replay>) {
        let debt = CPU_DEBT.with(|d| d.replace(0));
        CPU_SPENT.with(|spent| spent.set(spent.get() + debt));
        self.drain();
        self.advance::<E>(ring, replay, debt, false);
    }

    /// Plays `clocks` on, or up to the next event (`to_event`, outside the interrupt): the steps,
    /// the events (pending while the interrupt runs), the next entries. Whether it stopped at an
    /// event
    fn advance<E: TrainEncoder>(&mut self, ring: &E::Ring, replay: &mut Option<E::Replay>, clocks: u64, to_event: bool) -> bool {
        let target = self.now.saturating_add(clocks);
        while self.playing {
            let step = (!self.stepped && self.current.steps != 0).then(|| self.start + self.current.step_at as u64);
            let event = match self.evented {
                true => None,
                false => self.current.event_at.map(|at| self.start + at as u64),
            };
            let end = self.start + self.current.clocks as u64;
            let next = [step, event, self.overflow, Some(end)].into_iter().flatten().min().unwrap_or(end);
            if next > target {
                break;
            }
            self.now = next;
            if step == Some(next) {
                self.stepped = true;
                let bits = self.current.steps;
                if let Some(head) = self.head.as_mut() {
                    let position = head.step(bits);
                    self.played.steps.push((next, bits, position));
                }
            } else if event == Some(next) || self.overflow == Some(next) {
                if event == Some(next) {
                    self.evented = true;
                } else {
                    self.overflow = None;
                }
                self.flag = true;
                if self.in_irq {
                    self.pending = true;
                } else if to_event {
                    return true;
                }
            } else {
                // The update: the preloaded entry plays, and the burst loads the next one
                let overflowed = self.current.event_at.is_none();
                self.index += 1;
                assert!(self.index < 10_000_000, "the train never ends");
                self.start = end;
                self.play(self.preload);
                self.preload = Self::load::<E>(ring, replay, self.index + 1);
                self.stepped = false;
                self.evented = false;
                self.overflow = overflowed.then_some(end + self.current.step_at as u64);
            }
        }
        if !to_event || !self.playing {
            self.now = self.now.max(target.min(self.now.saturating_add(clocks)));
        }
        false
    }
}

/// The board while the engine's interrupt takes time (see [Player])
struct Slow<E: TrainEncoder> {
    ring: E::Ring,
    player: core::cell::RefCell<Player>,
    /// The levels of the pins as the entries play (see [Player::load])
    replay: core::cell::RefCell<Option<E::Replay>>,
}

impl<E: TrainEncoder> StepEngineHw for Slow<E> {
    const NEW: Self = Self {
        ring: E::RING,
        player: core::cell::RefCell::new(Player::NEW),
        replay: core::cell::RefCell::new(None),
    };
    type Encoder = E;

    fn ring(&mut self) -> &mut E::Ring {
        self.player.get_mut().catch_up::<E>(&self.ring, self.replay.get_mut());
        CPU_DEBT.with(|d| d.set(d.get() + WRITE_COST));
        &mut self.ring
    }

    fn start(&mut self) {
        let (player, replay) = (self.player.get_mut(), self.replay.get_mut());
        player.catch_up::<E>(&self.ring, replay);
        player.index = 0;
        player.start = player.now;
        let first = Player::load::<E>(&self.ring, replay, 0);
        player.play(first);
        player.preload = Player::load::<E>(&self.ring, replay, 1);
        player.stepped = false;
        player.evented = false;
        player.overflow = None;
        player.playing = true;
        player.starts += 1;
    }

    fn stop(&mut self) {
        let player = self.player.get_mut();
        player.catch_up::<E>(&self.ring, self.replay.get_mut());
        player.playing = false;
    }

    fn active_index(&self) -> u32 {
        let mut player = self.player.borrow_mut();
        player.catch_up::<E>(&self.ring, &mut self.replay.borrow_mut());
        let lagging = player.index > 0 && player.now - player.start < BURST_LAG;
        (player.index - lagging as u32) % E::LEN as u32
    }

    fn pend() {}
}

/// The engine's interrupt, again while an event came meanwhile; then the rest of its time played
fn interrupt<E: TrainEncoder>(engine: &mut StepEngine<Slow<E>>, timer: &SoftTimer) {
    loop {
        let event = {
            let player = engine.hw.player.get_mut();
            player.in_irq = true;
            player.pending = false;
            core::mem::take(&mut player.flag)
        };
        let before = CPU_SPENT.with(|spent| spent.get());
        engine.irq(timer, event);
        let hw = &mut engine.hw;
        let player = hw.player.get_mut();
        player.catch_up::<E>(&hw.ring, hw.replay.get_mut());
        let spent = CPU_SPENT.with(|spent| spent.get()) - before;
        LONGEST_IRQ.with(|longest| longest.set(longest.get().max(spent)));
        player.in_irq = false;
        if !player.pending {
            break;
        }
    }
}

/// The engine playing `plans` with an interrupt that takes `render` clocks per tick rendered.
/// The steps and outputs played, the stats, the trains started
fn slow_engine<E: TrainEncoder>(plans: &[StepPlan], render: u64) -> (Played, EngineStats, u32) {
    let timer = new_timer();
    SLOW_TIMER.with(|t| t.set(&timer as *const SoftTimer));
    RENDER_COST.with(|c| c.set(render));
    CPU_DEBT.with(|d| d.set(0));
    LONGEST_IRQ.with(|longest| longest.set(0));
    let mut engine = std::boxed::Box::new(StepEngine::<Slow<E>>::new());
    engine.hw.player.get_mut().head = Some(Head::new());
    let mut queue = plans.iter().peekable();
    loop {
        feed(&timer, &mut queue);
        if !engine.hw.player.get_mut().playing {
            if queue.peek().is_none() && !timer.is_busy() {
                break;
            }
            timer.with(|ex| {
                if ex.has_work() {
                    ex.mode = StepMode::Engine;
                }
            });
            interrupt(&mut engine, &timer);
            assert!(
                engine.hw.player.get_mut().playing || !timer.is_busy(),
                "plans queued and nothing to play"
            );
            continue;
        }
        let hw = &mut engine.hw;
        hw.player.get_mut().advance::<E>(&hw.ring, hw.replay.get_mut(), u64::MAX, true);
        interrupt(&mut engine, &timer);
    }
    SLOW_TIMER.with(|t| t.set(core::ptr::null()));
    RENDER_COST.with(|c| c.set(0));
    let player = core::mem::replace(engine.hw.player.get_mut(), Player::NEW);
    (player.played, engine.stats, player.starts)
}

/// Fast reversals: X and Y stepping on most ticks, their directions changing at every window (a
/// zigzag or an arc at speed)
pub(crate) fn zigzag() -> Vec<StepPlan> {
    let (x, y) = (CoordSel::X, CoordSel::Y);
    (0..160u32)
        .map(|k| {
            let ticks = 6 + k % 9;
            let forward = match k % 4 {
                0 => x | y,
                1 => x,
                2 => CoordSel::empty(),
                _ => y,
            };
            window(k, ticks, &[(x, ticks - k % 2), (y, ticks / 2 + k % 3)], forward)
        })
        .collect()
}

/// A long diagonal at speed (`G0 X1000 Y1000` from X100 Y100): X and Y stepping together, at
/// 4.24 ticks a step and at one step a tick, and a near-diagonal (their steps apart in the tick)
pub(crate) fn diagonal() -> Vec<StepPlan> {
    let (x, y) = (CoordSel::X, CoordSel::Y);
    let mut plans = Vec::new();
    for k in 0..120u32 {
        let (ticks, sx, sy) = match k / 40 {
            0 => (400, 94, 94),
            1 => (400, 400, 400),
            _ => (400, 94, 91),
        };
        plans.push(window(k, ticks, &[(x, sx), (y, sy)], x | y));
    }
    plans
}

/// Where two trajectories part (the motor, its first step that differs), if they do
pub(crate) fn parting(a: &Trajectory, b: &Trajectory) -> Option<(usize, usize)> {
    (0..4).find_map(|m| (0..a[m].len().max(b[m].len())).find(|&k| a[m].get(k) != b[m].get(k)).map(|k| (m, k)))
}

/// The engine's interrupt takes time (a tick rendered takes up to the engine's bound, two ticks: on
/// the SKR, when it ran this engine, less than half of one): the timers play on meanwhile. Every step as the ticker's, in its
/// direction, also through the underruns of a renderer slower than the train
#[test]
fn a_slow_interrupt_loses_no_step() {
    fn check<E: TrainEncoder>(name: &str, plans: &[StepPlan]) {
        let reference = trajectory(&ticker(plans));
        let mut underruns = 0;
        // Up to 1.75 ticks per tick rendered
        for render in [0, 300, 800, 1200, 1500, 2000, 2800].map(|clocks: u64| clocks * E::TICK_CLOCKS as u64 / 1600) {
            let (played, stats, starts) = slow_engine::<E>(plans, render);
            underruns += stats.underruns;
            let run = trajectory(&played);
            if let Some((m, k)) = parting(&run, &reference) {
                panic!(
                    "{}, {} clocks per tick rendered: motor {} parted at step {} of {} ({} played): {:?} for {:?}; \
                     {} trains, {} underruns, final {:?} for {:?}",
                    name,
                    render,
                    m,
                    k,
                    reference[m].len(),
                    run[m].len(),
                    run[m].get(k),
                    reference[m].get(k),
                    starts,
                    stats.underruns,
                    run[m].last(),
                    reference[m].last(),
                );
            }
        }
        assert!(underruns > 0, "{}: the slowest renderers must fall behind the train", name);
    }
    check::<Mks<true>>("motion, BSRR edge", &motion());
    check::<Mks<false>>("motion, BSRR pulsed", &motion());
    check::<Mks<true>>("zigzag, BSRR edge", &zigzag());
    check::<Mks<false>>("zigzag, BSRR pulsed", &zigzag());
    check::<MksBuilt<false>>("zigzag, MKS as built, pulsed", &zigzag());
    check::<MksBuilt<true>>("motion, MKS as built, edge", &motion());
    check::<MksBuilt<false>>("diagonal, MKS as built, pulsed", &diagonal());
}

/// A train starting slowly, as a move from rest does (its first steps milliseconds apart): X
/// alone, then X and Y
fn slow_start() -> Vec<StepPlan> {
    let (x, y) = (CoordSel::X, CoordSel::Y);
    let mut plans = Vec::new();
    for (k, (ticks, steps)) in [(400, 1), (200, 2), (100, 3), (60, 5), (40, 8), (20, 10), (20, 20)].iter().enumerate() {
        plans.push(window(k as u32, *ticks, &[(x, *steps)], x));
    }
    for (k, (ticks, steps)) in [(300, 1), (100, 3), (40, 8), (20, 20)].iter().enumerate() {
        plans.push(window(7 + k as u32, *ticks, &[(x, *steps), (y, *steps)], x | y));
    }
    plans
}

/// The start of a train is bounded as a refill is ([StepEngine::REFILL_WORK] units of work): a
/// train starting slowly does not render its silent first milliseconds before its timers start
/// (the SKR, when it ran this engine: 1.2 ms in one interrupt, 2026-12-10). Every step as the ticker's, no underrun
#[test]
fn a_train_starting_slowly_starts_at_once() {
    fn check<E: TrainEncoder>(name: &str) {
        let plans = slow_start();
        let reference = trajectory(&ticker(&plans));
        // Half a tick per tick rendered (the SKR, when it ran this engine, rendered one in less)
        let render = 800 * E::TICK_CLOCKS as u64 / 1600;
        let (played, stats, starts) = slow_engine::<E>(&plans, render);
        let longest = LONGEST_IRQ.with(|longest| longest.get());
        assert_eq!(parting(&trajectory(&played), &reference), None, "{}", name);
        assert_eq!((starts, stats.underruns), (1, 0), "{}", name);
        let work = StepEngine::<Slow<E>>::REFILL_WORK as u64;
        let bound = work * render + (2 * work + 8) * WRITE_COST;
        assert!(longest <= bound, "{}: an interrupt took {} clocks, {} at most", name, longest, bound);
    }
    check::<MksBuilt<true>>("MKS as built, edge");
    check::<MksBuilt<false>>("MKS as built, pulsed");
}
