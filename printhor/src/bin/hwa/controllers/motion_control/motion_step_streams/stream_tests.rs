//! The step streams against the step ticker: the same plans run by the ticker (a tick at a time)
//! and by the engine, its rings played by a replica of the SKR Mini E3 V3's hardware ([Replica]):
//! two free-running timers (X and Z on a 16-bit one, E and Y on a 32-bit one), a DMA stream per
//! motor loading the next time at each match (Z's in software: its compare interrupt, slower, with
//! its safety for a time already past), the compare of the engine's interrupt. The time runs while
//! the interrupt does: each access to the hardware takes [Replica::cost].
//!
//! The plans, the ticker and the machine ([Head]) are those of the step engine's tests.
use super::super::motion_step_engine::engine_tests::{
    Head, Played, Trajectory, alone, diagonal, feed, laser_job, motion, motors, new_timer, parting, ticker, trajectory,
    zigzag,
};
use super::*;
use crate::hwa::controllers::StepPlan;
use core::cell::RefCell;
use std::vec::Vec;

/// The entries of each ring
const LEN: usize = 64;

/// A tick (counts)
const TICK: u64 = COUNTS_PER_TICK as u64;

/// The motors: E 0, X 1, Y 2, Z 3. Z's stream is its compare interrupt
const Z: usize = 3;

/// E and Y on the 32-bit timer, X and Z on the 16-bit one
const WIDTHS: [Width; MOTORS] = [Width::Word, Width::Half, Width::Word, Width::Half];

/// After a match, when the stream's next time is in the compare (counts): the DMA within the
/// count; Z's interrupt later
const LOAD_LATENCY: [u64; MOTORS] = [1, 1, 1, 6];

/// The latency of the engine's interrupt after its event (counts)
const IRQ_LATENCY: u64 = 2;

/// The idle time between two batches of plans (counts)
const IDLE: u64 = 1000 * TICK;

/// The hardware's state
struct State {
    now: u64,
    /// The time each access to the hardware takes (counts)
    cost: u64,
    /// The rings of X and Z (16 bits), of E and Y (32 bits)
    half: [[u16; LEN]; 2],
    word: [[u32; LEN]; 2],
    /// Per motor: its compare (the low half on the 16-bit timer)
    ccr: [u32; MOTORS],
    /// The slot its stream loads next
    next: [u32; MOTORS],
    /// Toggling and loading (unparked)
    streaming: [bool; MOTORS],
    level: [bool; MOTORS],
    /// Its compare matches from this time on
    from: [u64; MOTORS],
    /// The engine's interrupt
    event: Option<u32>,
    /// The edges: time, motor, the level after it
    edges: Vec<(u64, usize, bool)>,
    /// Parks that changed a pin (a phantom edge)
    phantoms: u32,
    /// Times loaded behind the counter (matched a whole turn later): a DMA stream too slow, or a
    /// compare written too late
    misses: u32,
    /// Z's interrupt found its time past (its safety moved it)
    late: u32,
}

impl State {
    const NEW: Self = Self {
        now: 0,
        cost: 1,
        half: [[0; LEN]; 2],
        word: [[0; LEN]; 2],
        ccr: [0; MOTORS],
        next: [0; MOTORS],
        streaming: [false; MOTORS],
        level: [false; MOTORS],
        from: [0; MOTORS],
        event: None,
        edges: Vec::new(),
        phantoms: 0,
        misses: 0,
        late: 0,
    };

    fn modulus(m: usize) -> u64 {
        match WIDTHS[m] {
            Width::Half => 1 << 16,
            Width::Word => 1 << 32,
        }
    }

    fn slot(&self, m: usize, k: u32) -> u32 {
        let k = k as usize % LEN;
        match m {
            0 => self.word[0][k],
            1 => self.half[0][k] as u32,
            2 => self.word[1][k],
            _ => self.half[1][k] as u32,
        }
    }

    /// How far ahead of `t` the compare value `ccr` of motor `m` is (counts)
    fn ahead(m: usize, ccr: u32, t: u64) -> u64 {
        let modulus = Self::modulus(m);
        (ccr as u64 + modulus - t % modulus) % modulus
    }

    /// The hardware runs up to `until`
    fn play(&mut self, until: u64) {
        for m in 0..MOTORS {
            while self.streaming[m] {
                let t = self.from[m] + Self::ahead(m, self.ccr[m], self.from[m]);
                if t > until {
                    break;
                }
                self.level[m] = !self.level[m];
                self.edges.push((t, m, self.level[m]));
                let raw = self.slot(m, self.next[m]);
                self.next[m] = (self.next[m] + 1) % LEN as u32;
                let load = t + LOAD_LATENCY[m];
                let ahead = Self::ahead(m, raw, load);
                let behind = ahead >= Self::modulus(m) / 2;
                if m == Z && (behind || ahead == 0) {
                    // The board's safety: a time not ahead of the counter, two counts ahead
                    self.ccr[m] = ((load + 2) % Self::modulus(m)) as u32;
                    self.late += 1;
                } else {
                    self.misses += behind as u32;
                    self.ccr[m] = raw;
                }
                self.from[m] = load;
            }
        }
    }

    /// An access to the hardware: its time runs
    fn access(&mut self) {
        self.now += self.cost;
        self.play(self.now);
    }
}

/// The SKR Mini E3 V3's step streams, replicated
struct Replica<const EDGE: bool> {
    s: RefCell<State>,
}

impl<const EDGE: bool> StreamHw for Replica<EDGE> {
    const NEW: Self = Self {
        s: RefCell::new(State::NEW),
    };
    const MODE: StepPulseMode = match EDGE {
        true => StepPulseMode::Edge,
        false => StepPulseMode::Pulsed,
    };
    const LEN: usize = LEN;
    const WIDTH: [Width; MOTORS] = WIDTHS;
    const PULSE: [u32; MOTORS] = [6, 6, 6, 32];
    const MIN_GAP: [u32; MOTORS] = [4, 4, 4, 32];
    const LEAD: u32 = 4 * COUNTS_PER_TICK;

    fn now(&self) -> u32 {
        let mut s = self.s.borrow_mut();
        s.access();
        s.now as u32
    }

    fn ring(&mut self, motor: usize) -> Ring<'_> {
        let s = self.s.get_mut();
        s.access();
        match motor {
            0 => Ring::Word(&mut s.word[0]),
            1 => Ring::Half(&mut s.half[0]),
            2 => Ring::Word(&mut s.word[1]),
            _ => Ring::Half(&mut s.half[1]),
        }
    }

    fn read_index(&self, motor: usize) -> u32 {
        let mut s = self.s.borrow_mut();
        s.access();
        s.next[motor]
    }

    fn compare(&self, motor: usize) -> u32 {
        let mut s = self.s.borrow_mut();
        s.access();
        s.ccr[motor]
    }

    fn set_compare(&mut self, motor: usize, t: u32) {
        let s = self.s.get_mut();
        s.access();
        let from = s.now + 1;
        let ccr = compared(WIDTHS[motor], t);
        s.misses += (State::ahead(motor, ccr, from) >= State::modulus(motor) / 2) as u32;
        s.ccr[motor] = ccr;
        s.from[motor] = from;
    }

    fn park(&mut self, motor: usize, high: bool) {
        let s = self.s.get_mut();
        s.access();
        s.phantoms += (s.level[motor] != high) as u32;
        s.level[motor] = high;
        s.streaming[motor] = false;
    }

    fn unpark(&mut self, motor: usize) {
        let s = self.s.get_mut();
        s.access();
        s.streaming[motor] = true;
    }

    fn set_event(&mut self, t: Option<u32>) {
        let s = self.s.get_mut();
        s.access();
        s.event = t;
    }

    fn pend() {}

    fn steps_to_timer(&mut self) -> u8 {
        let s = self.s.get_mut();
        (0..MOTORS).fold(0, |levels, m| levels | ((s.level[m] as u8) << m))
    }
}

/// A run of the engine
struct Run {
    /// The steps at their edge (the rise, pulsed), the outputs when the interrupt wrote them
    played: Played,
    stats: EngineStats,
    /// Where the time line shifted later, and by how much ([StreamEngine::shifts])
    shifts: Vec<(u64, u64)>,
    /// The edges, per motor: time, level after it
    edges: [Vec<(u64, bool)>; MOTORS],
    phantoms: u32,
    misses: u32,
    /// Z's times its interrupt found past
    late: u32,
    irqs: u32,
}

/// A misbehaving interrupt: held off at its interrupts `from..from + times` by `delay` counts each
#[derive(Clone, Copy)]
struct Hold {
    from: u32,
    times: u32,
    delay: u64,
}

const NO_HOLD: Hold = Hold {
    from: u32::MAX,
    times: 0,
    delay: 0,
};

/// The engine playing `batches` of plans (the next one queued once the train stopped, after
/// [IDLE]), each access to the hardware taking `cost` counts, its interrupt held off as `hold`
fn streams<const EDGE: bool>(batches: &[Vec<StepPlan>], cost: u64, hold: Hold) -> Run {
    let timer = new_timer();
    let mut engine = std::boxed::Box::new(StreamEngine::<Replica<EDGE>>::new());
    engine.hw.s.get_mut().cost = cost;
    let mut batches = batches.iter();
    let no_plans: &[StepPlan] = &[];
    let mut queue = no_plans.iter().peekable();
    let mut irqs = 0u32;
    loop {
        assert!(irqs < 1_000_000, "the train never ends");
        if !engine.running {
            if queue.peek().is_none() {
                match batches.next() {
                    Some(batch) => queue = batch.iter().peekable(),
                    None if !timer.is_busy() => break,
                    None => {}
                }
            }
            {
                let s = engine.hw.s.get_mut();
                s.now += IDLE;
                let now = s.now;
                s.play(now);
            }
            feed(&timer, &mut queue);
            // The kick of the plans queued (`step-engine-dma`)
            timer.with(|ex| {
                if ex.has_work() {
                    ex.mode = StepMode::Engine;
                }
            });
            engine.irq(&timer);
            assert!(engine.running || !timer.is_busy(), "plans queued and nothing to play");
            continue;
        }
        irqs += 1;
        let s = engine.hw.s.get_mut();
        let event = s.event.expect("a train plays without its interrupt");
        let ahead = (event.wrapping_sub(s.now as u32) as i32).max(0) as u64;
        let mut at = s.now + ahead + IRQ_LATENCY;
        if (hold.from..hold.from.saturating_add(hold.times)).contains(&irqs) {
            at += hold.delay;
        }
        s.play(at);
        s.now = at;
        feed(&timer, &mut queue);
        engine.irq(&timer);
    }
    // Long after: nothing moves
    let s = engine.hw.s.get_mut();
    let end = s.now + 100_000 * TICK;
    let edges = s.edges.len();
    s.play(end);
    assert_eq!(s.edges.len(), edges, "edges after the train ended");
    assert!(s.streaming.iter().all(|streaming| !streaming), "a motor streaming after the train ended");
    // The steps and the outputs, in time order (the outputs first)
    let mut edges = core::mem::take(&mut s.edges);
    edges.sort_by_key(|(t, m, _)| (*t, *m));
    let mut per_motor: [Vec<(u64, bool)>; MOTORS] = Default::default();
    for (t, m, level) in &edges {
        per_motor[*m].push((*t, *level));
    }
    let mut outputs: Vec<(u64, Output)> = engine.log.iter().map(|(t, o)| (*t as u64, *o)).collect();
    outputs.sort_by_key(|(t, _)| *t);
    let (mut head, mut played) = (Head::new(), Played::default());
    let mut pending = outputs.iter().peekable();
    for (t, m, level) in edges {
        while let Some((at, output)) = pending.next_if(|(at, _)| *at <= t) {
            head.output(output);
            played.outputs.push((*at, *output));
        }
        if EDGE || level {
            let bits = 1u16 << (m + 2);
            played.steps.push((t, bits, head.step(bits)));
        }
    }
    for (at, output) in pending {
        head.output(output);
        played.outputs.push((*at, *output));
    }
    Run {
        played,
        stats: engine.stats,
        shifts: engine.shifts.iter().map(|(t, by)| (*t as u64, *by as u64)).collect(),
        edges: per_motor,
        phantoms: s.phantoms,
        misses: s.misses,
        late: s.late,
        irqs,
    }
}

/// The pins as the drivers see them: no phantom edge, no time missed, the pulses (pulsed) as wide
/// as the board's, the edges of a motor its shortest gap apart (but Z's late ones)
fn sound<const EDGE: bool>(run: &Run) {
    assert_eq!((run.phantoms, run.misses), (0, 0), "phantom edges, times missed");
    type R<const E: bool> = Replica<E>;
    for (m, edges) in run.edges.iter().enumerate() {
        for pair in edges.windows(2) {
            let ((a, rise), (b, _)) = (pair[0], pair[1]);
            let gap = b - a;
            let wanted = match (EDGE, rise) {
                (false, true) => R::<EDGE>::PULSE[m],
                _ => R::<EDGE>::MIN_GAP[m],
            } as u64;
            assert!(gap >= wanted || (m == Z && gap >= 2), "motor {}: edges {} counts apart at {}", m, gap, a);
        }
        if !EDGE {
            assert!(edges.iter().step_by(2).all(|(_, level)| *level), "motor {}: a fall without its rise", m);
            assert!(edges.len() % 2 == 0, "motor {}: a pulse never ends", m);
        }
    }
}

/// The time line shifted before `t`
fn late(shifts: &[(u64, u64)], t: u64) -> u64 {
    shifts.iter().filter(|(from, _)| *from <= t).map(|(_, by)| *by).sum()
}

/// The outputs, in order
fn outputs(played: &Played) -> Vec<Output> {
    played.outputs.iter().map(|(_, output)| *output).collect()
}

/// Every step where the DDA of the ticker crossed it within its tick, from the start of the
/// train, later by the shifts before it (the start, the windows stretched); off that time by the
/// rounding of the ticker's fraction (a count), or nudged (counted, its gap at most). The same
/// trajectory, the same outputs in the same order, a sound train. Returns the run
fn same_steps<const EDGE: bool>(plans: Vec<StepPlan>) -> Run {
    let reference = ticker(&plans);
    let run = streams::<EDGE>(&[plans], 1, NO_HOLD);
    assert_eq!(parting(&trajectory(&run.played), &trajectory(&reference)), None, "the trajectories part");
    assert_eq!(outputs(&run.played), outputs(&reference));
    sound::<EDGE>(&run);
    assert_eq!((run.stats.starts, run.stats.underruns, run.stats.early_outputs), (1, 0, 0));
    // The train's start: the first shift (from the counter at the start)
    let (start, by) = run.shifts.first().copied().expect("the start of the train");
    let origin = start - by;
    let mut expected: [Vec<u64>; MOTORS] = Default::default();
    for ((t, bits, _), at) in reference.steps.iter().zip(reference.at.iter()) {
        for m in motors(*bits) {
            expected[m].push(origin + (t + 1) * TICK - at[m] as u64);
        }
    }
    let gap = Replica::<EDGE>::MIN_GAP.iter().copied().max().unwrap_or(0) as u64;
    let (mut off, mut exact, mut all) = (0u32, 0u32, 0u32);
    for (m, expected) in expected.iter().enumerate() {
        let played: Vec<u64> = run.played.steps.iter().filter(|(_, bits, _)| motors(*bits).any(|k| k == m)).map(|(t, _, _)| *t).collect();
        assert_eq!(played.len(), expected.len(), "motor {}", m);
        for (k, (t, e)) in played.iter().zip(expected.iter()).enumerate() {
            let t = t - late(&run.shifts, *t);
            let error = t.abs_diff(*e);
            assert!(error <= gap, "motor {} step {}: at {} for {}", m, k, t, e);
            off += (error > 1) as u32;
            exact += (error == 0) as u32;
            all += 1;
        }
    }
    assert!(off <= run.stats.nudged, "{} steps off their time, {} nudged", off, run.stats.nudged);
    assert!(4 * exact > 3 * all, "{} of {} steps on the ticker's count", exact, all);
    run
}

#[test]
fn the_fraction_is_exact() {
    let mut seed = 0x9E37_79B9_7F4A_7C15u64;
    let mut random = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        seed
    };
    let check = |x: u32, r: u32| assert_eq!(fraction(x, r) as u64, ((x as u64) << 6) / r as u64, "{} / {}", x, r);
    for r in [1, 2, 63, 64, 65, 1 << 31, (1 << 31) + 1, u32::MAX - 1, u32::MAX] {
        for x in [0, r / 2, r.saturating_sub(1), r / 3, r / 64] {
            if x < r {
                check(x, r);
            }
        }
    }
    for _ in 0..200_000 {
        let r = (random() as u32).max(1) >> (random() % 32);
        let r = r.max(1);
        check((random() % r as u64) as u32, r);
    }
}

#[test]
fn the_streams_step_as_the_ticker() {
    for edge in [true, false] {
        let run = match edge {
            true => same_steps::<true>(motion()),
            false => same_steps::<false>(motion()),
        };
        // The window of 600 ticks: X parked between its steps
        assert!(run.stats.parks > 0);
        assert_eq!(run.late, 0, "Z's interrupt in time");
    }
}

/// One motor at a time, no output between its steps: every step on the ticker's time, a count off
/// at most (its fraction rounded), none nudged, nothing stretched
#[test]
fn a_motor_alone_steps_on_its_time() {
    fn check<const EDGE: bool>() {
        let run = same_steps::<EDGE>(alone());
        assert_eq!((run.stats.nudged, run.stats.stretched), (0, 0));
        assert!(run.played.steps.iter().any(|(t, _, _)| t % TICK != 0), "steps within the ticks");
    }
    check::<true>();
    check::<false>();
}

/// The tools of a laser job: the same outputs in the same order, the same trajectory, and each
/// output written when its window starts, within the interrupt's latency (a driver's earlier, its
/// steps after it)
#[test]
fn the_streams_write_the_tools_on_time() {
    fn check<const EDGE: bool>() {
        let plans = laser_job();
        let reference = ticker(&plans);
        let run = same_steps::<EDGE>(plans);
        assert!(
            reference.outputs.iter().any(|(_, o)| matches!(o, Output::Laser(p) if *p > 0)),
            "a laser job"
        );
        let (start, by) = run.shifts[0];
        let origin = start - by;
        let early = (Replica::<EDGE>::LEAD + PRIME_TICKS * COUNTS_PER_TICK) as i64;
        for ((t, output), (k, _)) in run.played.outputs.iter().zip(reference.outputs.iter()) {
            // Before its window: the shifts of its window too
            let shift = (t - late(&run.shifts, t + early as u64)) as i64 - (origin + k * TICK) as i64;
            // The ticker writes them with the steps of its tick before the window (after them) or
            // with those of its first one (before them)
            assert!((-early..=2 * TICK as i64).contains(&shift), "{:?} {} counts from its window", output, shift);
        }
    }
    check::<true>();
    check::<false>();
}

/// The plans run dry and come back: the train ends, and starts again
#[test]
fn a_train_stops_and_starts_again() {
    fn check<const EDGE: bool>() {
        let plans = motion();
        let (first, second) = plans.split_at(9);
        let reference = ticker(&plans);
        let run = streams::<EDGE>(&[first.to_vec(), second.to_vec()], 1, NO_HOLD);
        assert_eq!(parting(&trajectory(&run.played), &trajectory(&reference)), None);
        assert_eq!(outputs(&run.played), outputs(&reference));
        assert_eq!((run.stats.starts, run.stats.underruns), (2, 0));
        sound::<EDGE>(&run);
    }
    check::<true>();
    check::<false>();
}

/// The interrupt held off longer than the rings last (5 ms, several times in a row) at many points
/// of the motion: the motors run dry and park, the time line shifts, nothing is lost or played the
/// other way round (the steps after a driver change wait for its output)
#[test]
fn a_held_off_interrupt_loses_no_step() {
    fn check<const EDGE: bool>(plans: &[StepPlan], every: u32) {
        let reference = ticker(plans);
        let expected = trajectory(&reference);
        let quiet = streams::<EDGE>(&[plans.to_vec()], 1, NO_HOLD);
        let mut underruns = 0;
        for from in (1..quiet.irqs).step_by(every as usize) {
            let hold = Hold {
                from,
                times: 1 + from % 3,
                delay: 12_800,
            };
            let run = streams::<EDGE>(&[plans.to_vec()], 1, hold);
            assert_eq!(parting(&trajectory(&run.played), &expected), None, "held off at {}", from);
            assert_eq!(outputs(&run.played), outputs(&reference), "held off at {}", from);
            sound::<EDGE>(&run);
            underruns += run.stats.underruns;
        }
        assert!(underruns > 0, "the rings must run dry");
    }
    check::<true>(&motion(), 7);
    check::<false>(&motion(), 7);
    check::<true>(&zigzag(), 23);
    check::<false>(&laser_job(), 5);
}

/// A slow interrupt (each access to the hardware a few counts, its batches tens of µs): the same
/// trajectory and outputs, a sound train
#[test]
fn a_slow_interrupt_loses_no_step() {
    fn check<const EDGE: bool>(plans: Vec<StepPlan>, cost: u64) -> Run {
        let reference = ticker(&plans);
        let run = streams::<EDGE>(&[plans], cost, NO_HOLD);
        let expected: Trajectory = trajectory(&reference);
        assert_eq!(parting(&trajectory(&run.played), &expected), None, "cost {}", cost);
        assert_eq!(outputs(&run.played), outputs(&reference));
        sound::<EDGE>(&run);
        run
    }
    for cost in [3, 8] {
        check::<true>(zigzag(), cost);
        check::<false>(zigzag(), cost);
        check::<true>(diagonal(), cost);
    }
    // At speed, as fast as it gets: nothing late at a modest cost
    let run = check::<false>(diagonal(), 2);
    assert_eq!(run.stats.underruns, 0);
}

/// The DDA's work: a few motor-ticks per step of the motion (its windows' ticks, per motor that
/// steps in them), and the interrupt about every [REFILL_TICKS] ticks
#[test]
fn the_producer_runs_each_motor_only() {
    let plans = diagonal();
    let reference = ticker(&plans);
    let run = streams::<true>(&[plans], 1, NO_HOLD);
    let steps = reference.steps.iter().map(|(_, bits, _)| bits.count_ones()).sum::<u32>();
    let ticks = reference.steps.last().map(|(t, _, _)| *t).unwrap_or(0) as u32;
    // Two motors: their ticks, and their primes
    assert!(run.stats.ticks <= 2 * ticks + 2 * PRIME_TICKS * plans_len(), "{} motor-ticks for {} ticks", run.stats.ticks, ticks);
    assert_eq!(run.stats.entries, steps);
    assert!(run.irqs <= ticks / REFILL_TICKS + 8 * plans_len(), "{} interrupts in {} ticks", run.irqs, ticks);

    fn plans_len() -> u32 {
        diagonal().len() as u32
    }
}


/// Input shaping: the tool changes lag the head ([super::super::motion_step_plan_executor]'s
/// delay line). The same outputs in the same order as the ticker, the same trajectory, each
/// delayed change within a tick of where the ticker applies it
#[cfg(feature = "with-input-shaping")]
#[test]
fn the_streams_delay_the_tools_as_the_ticker() {
    fn check<const EDGE: bool>(delay_us: u16) {
        let mut plans = laser_job();
        for plan in plans.iter_mut() {
            plan.tool_delay_us = delay_us;
        }
        let reference = ticker(&plans);
        let run = streams::<EDGE>(&[plans], 1, NO_HOLD);
        assert_eq!(parting(&trajectory(&run.played), &trajectory(&reference)), None, "delay {}", delay_us);
        assert_eq!(outputs(&run.played), outputs(&reference), "delay {}", delay_us);
        sound::<EDGE>(&run);
        let (start, by) = run.shifts[0];
        let origin = start - by;
        let early = (Replica::<EDGE>::LEAD + PRIME_TICKS * COUNTS_PER_TICK) as i64;
        for ((t, output), (k, _)) in run.played.outputs.iter().zip(reference.outputs.iter()) {
            let shift = (t - late(&run.shifts, t + early as u64)) as i64 - (origin + k * TICK) as i64;
            assert!((-early..=2 * TICK as i64).contains(&shift), "{:?} {} counts from the ticker's", output, shift);
        }
    }
    let tick_us = crate::tasks::task_stepper::STEPPER_PLANNER_CLOCK_PERIOD_US as u16;
    for delay in [tick_us / 2, 3 * tick_us, 40 * tick_us, 400 * tick_us] {
        check::<true>(delay);
        check::<false>(delay);
    }
}
