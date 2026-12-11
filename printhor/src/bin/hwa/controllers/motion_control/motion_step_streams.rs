//! The step streams (`step-engine-dma` on the SKR Mini E3 V3, `srk_timer_engine_opt.md`): the plans
//! of the step executor played as one stream of step times per motor ([hwa::step_streams]).
//!
//! - **The producer.** Each motor's DDA runs **on its own**, window by window, up to its next step:
//!   the same `phase`, `rate` and `rate_inc` as the step ticker ([StepPlan::next]), so the same
//!   steps on the same ticks. A step's time is where the phase crossed it within its tick, in
//!   counts (2⁻⁶ of a tick: [fraction], shifts and subtractions, no division), and the time goes
//!   straight into the motor's ring. A tick without a step costs the loop a handful of
//!   instructions; a motor without steps, nothing. There is nothing per tick besides.
//! - **The windows** follow each other on the time line: a window starts where the one before
//!   ended ([StepPlan::carry_ticks], and its steps still pending after them, one per tick). Its
//!   outputs (the drivers, the tools: what the tick writes when a window starts) wait in a FIFO,
//!   stamped with their time: the start of the window.
//! - **The drivers.** A motor whose driver the window changes (its direction, enabled) waits for
//!   the output: its steps are written once the interrupt wrote it, never before, so that a late
//!   interrupt delays them instead of playing them the other way round. The output goes after the
//!   last edge of those motors and [StreamHw::LEAD] before their first step, early enough when it
//!   can (otherwise the window starts later: [EngineStats::stretched]).
//! - **The engine's interrupt** is a compare of the board's counter ([StreamHw::set_event]): at the
//!   time of the next output, or every [REFILL_TICKS] ticks. It writes the outputs due, parks the
//!   motors that ran out of steps, and writes the rings up to [HORIZON_TICKS] ahead, [REFILL_ENTRIES]
//!   entries at most (it comes back at once for the rest).
//! - **The guard, the park.** Every batch of times written ends with the motor's guard
//!   ([StreamHw::GUARD]). A motor that runs dry loads it and waits; the next interrupt parks it (its
//!   pin forced to its level, its stream off), and a batch for a parked motor writes its first time
//!   straight into its compare and unparks it. A batch for a motor that ran dry while it was
//!   written (the guard loaded meanwhile) fixes its compare the same way. A time written into a
//!   compare is [ARM_COUNTS] ahead of the counter, checked in the critical section of the write
//!   (the batch goes later otherwise): one already past would match a whole turn of the counter
//!   later. A compare found behind the counter all the same is armed again (the safety net:
//!   [EngineStats::rearms]), and no output goes before a step not played yet.
//! - **Ahead of the hardware.** A batch is short ([BATCH_ENTRIES], [BATCH_TICKS]) and starts
//!   [MARGIN_TICKS] ahead of the counter at least: the time it takes is far shorter, so the hardware
//!   never reaches a time not written yet. Behind that (the interrupt held off longer than the
//!   rings last: an underrun), the time line of the window shifts later from there (counted).
//! - **The watched plans** (homing, probing) are not produced: once everything before them played
//!   and every motor is parked, the step ticker runs them (it reads the end-stops at every tick),
//!   and hands the plans back.
//!
//! Only the engine's interrupt reaches the engine (the board's [StreamHw] included); the executor,
//! in a critical section per window.
use super::motion_step_plan::DdaLane;
#[cfg(doc)]
use super::motion_step_plan::StepPlan;
use super::motion_step_plan_executor::{
    NO_OUTPUT, Output, RENDER_OUTPUTS, SoftTimer, StepMode, StepPlanExecutor, TickerState, WindowBegin,
};
use crate::hwa;
use hwa::step_engine::StepPulseMode;
use hwa::step_streams::{COUNT_BITS, COUNTS_PER_TICK, MOTORS, Ring, Slot, StreamHw, Width};

/// Outputs waiting for their time
const OUTPUT_SLOTS: usize = 32;

/// The interrupt comes back this often at least while a train plays (ticks): 0.4 ms at 40 kHz
const REFILL_TICKS: u32 = 16;

/// How far ahead of the counter the rings are written (ticks): 2 ms at 40 kHz, or what a ring
/// holds. Far less than the guard of a 16-bit timer: a time in a ring is never a whole turn of its
/// counter ahead
const HORIZON_TICKS: u32 = 80;

/// A train starts (or goes on after the plans ran out) this far ahead of the counter at least
/// (ticks): its first batches are written meanwhile
const START_TICKS: u32 = 6;

/// A batch starts this far ahead of the counter at least (ticks): it is written well within it.
/// Closer (the interrupt held off), the time line shifts later (an underrun)
const MARGIN_TICKS: u32 = 3;

/// A time written straight into a compare (a parked motor's first, or that of one that ran dry)
/// is this far ahead of the counter at least (counts), checked once its batch is written, in the
/// critical section of the write. A batch is not that far short of [MARGIN_TICKS] on every CPU
/// (on the SKR's Cortex-M0+, from flash, 16 entries take about as long): closer, the batch goes
/// later. A time already past would match a whole turn of the counter later: 20 ms on a 16-bit
/// timer, 22 minutes on a 32-bit one (the motor waits, the window with it, the motion queue fills)
const ARM_COUNTS: u32 = COUNTS_PER_TICK;

/// A compare of a motor streaming this far behind the counter (counts) matched no time: it would
/// wait a whole turn of the counter (no cause known left: a safety net). Far longer than a DMA
/// stream, or Z's interrupt (the highest level), take to load the next time after a match
const MISSED_COUNTS: u32 = COUNTS_PER_TICK / 4;

/// The checks of [ARM_COUNTS] before a compare is written anyway (the later ones allow for the time
/// the times take to delay)
const ARM_TRIES: u32 = 4;

/// The entries an interrupt writes at most (its time at the highest level); it comes back at once
/// for the rest
const REFILL_ENTRIES: u32 = 96;

/// The entries of a batch at most, and the ticks it runs at most: what the hardware could reach
/// before the batch ends is far ahead ([MARGIN_TICKS])
const BATCH_ENTRIES: u32 = 16;
const BATCH_TICKS: u32 = 128;

/// The ticks of a window run before its outputs are placed, to find the first steps of the motors
/// whose driver it changes (see [StreamEngine::open_window])
const PRIME_TICKS: u32 = 6;

/// The interrupt after one cut short by [REFILL_ENTRIES] (counts): the lower levels run meanwhile
const SHORT_COUNTS: u32 = 16;

/// The rounds of an interrupt at most: the outputs it wrote let the steps that waited for them go
/// on ([StreamEngine::serve])
const SERVE_ROUNDS: u32 = 4;

/// A parked motor's last edge, for its next step: long before it (no gap to keep)
const LONG_AGO: u32 = 1 << 24;

/// `a` before `b` (times, wrapping)
#[inline(always)]
const fn before(a: u32, b: u32) -> bool {
    (a.wrapping_sub(b) as i32) < 0
}

/// The later of two times (wrapping)
#[inline(always)]
const fn later(a: u32, b: u32) -> u32 {
    if before(a, b) { b } else { a }
}

/// What the compare of a motor of `width` holds of a time
#[inline(always)]
const fn compared(width: Width, t: u32) -> u32 {
    match width {
        Width::Half => t & 0xFFFF,
        Width::Word => t,
    }
}

/// Of the tick that just carried, how much of it was left when the phase crossed a step, in counts
/// (2⁻⁶ of a tick): `⌊64·x / r⌋`, `x` the phase past the step and `r` the rate that took it there
/// (`x < r`). Six steps of a restoring division, no `__aeabi_uidiv`: `x + y` stays `r`, and
/// `2x ≥ r` is `x ≥ y`, so nothing overflows. Unrolled by hand (`opt-level = "z"` keeps the loop:
/// its counter and its constant spill to the stack on the M0+, ~15 cycles a bit instead of ~7)
#[inline(always)]
pub(crate) const fn fraction(mut x: u32, r: u32) -> u32 {
    let mut y = r.wrapping_sub(x);
    let mut q = 0;
    macro_rules! bit {
        () => {
            q <<= 1;
            if x >= y {
                x -= y;
                y <<= 1;
                q += 1;
            } else {
                y -= x;
                x <<= 1;
            }
        };
    }
    bit!();
    bit!();
    bit!();
    bit!();
    bit!();
    bit!();
    let _ = (x, y);
    q
}

const _: () = assert!(COUNT_BITS == 6, "fraction() is unrolled for six bits");

/// What the engine counts (`M800`)
#[derive(Clone, Copy, Default, Debug)]
pub struct EngineStats {
    /// Trains started
    pub starts: u32,
    /// Ring entries written (a step, or the rise and the fall of a pulse)
    pub entries: u32,
    /// Windows started later: the output of a driver too close to the steps after it
    pub stretched: u32,
    /// The counts (2⁻⁶ of a tick) they and the underruns shifted the time line by
    pub stretched_clocks: u32,
    /// Steps later than their time: closer to the edge before them than the motor can take
    pub nudged: u32,
    /// Batches that found the counter too close (the interrupt held off): the time line shifted
    pub underruns: u32,
    /// Outputs written before their time (the FIFO full)
    pub early_outputs: u32,
    /// Motors parked (ran out of steps)
    pub parks: u32,
    /// The ticks the motors' DDA ran (a motor-tick each)
    pub ticks: u32,
    /// The counts the interrupt took past its start (2⁻⁶ of a tick): with [Self::ticks] and
    /// [Self::entries], its cycles per step
    pub produce_counts: u32,
    /// Batches whose first time, written straight into the compare, would have been past by then:
    /// written later instead (an underrun too, see [ARM_COUNTS])
    pub late_arms: u32,
    /// Compares found behind the counter (a time missed, see [MISSED_COUNTS]): re-armed ahead,
    /// with what the motor had queued
    pub rearms: u32,
    /// The interrupts served (measured on the board: not in the tests, which never read them)
    #[cfg(all(feature = "motion-metrics", not(test)))]
    pub irqs: u32,
    /// Their time, µs
    #[cfg(all(feature = "motion-metrics", not(test)))]
    pub irq_us: u32,
    /// The longest one, µs
    #[cfg(all(feature = "motion-metrics", not(test)))]
    pub irq_max_us: u32,
}

/// A motor's stream, as the engine left it
#[derive(Clone, Copy)]
struct Stream {
    /// Streaming: the slot of the guard. Parked: the slot the hardware loads next
    w: u32,
    /// Not parked (the first field that is not zero would put the engine's static in `.data`)
    streaming: bool,
    /// Its last edge written (streaming)
    last: u32,
    /// The level of its pin once every edge written played (edge mode)
    high: bool,
}

const PARKED: Stream = Stream {
    w: 0,
    streaming: false,
    last: 0,
    high: false,
};

/// A motor of the window being produced
#[derive(Clone, Copy, Default)]
struct Lane {
    dda: DdaLane,
    /// The ticks of the window its DDA ran
    tick: u32,
    /// Its steps in the window
    count: u32,
    /// A step found by [StreamEngine::open_window] and not written: its time from the window's start
    pending: Option<u32>,
}

const NO_LANE: Lane = Lane {
    dda: DdaLane {
        phase: 0,
        rate: 0,
        rate_inc: 0,
        remaining: 0,
        motor: 0,
    },
    tick: 0,
    count: 0,
    pending: None,
};

/// The window being produced
#[derive(Clone, Copy)]
struct Window {
    lanes: [Lane; MOTORS],
    len: u8,
    /// Its carry ticks ([StepPlan::carry_ticks])
    carry: u32,
    /// Its start (counts)
    base: u32,
}

/// One batch of a lane ([StreamEngine::batch]): its steps up to tick `horizon` of the window,
/// `cap` entries at most (whole steps), written from `slot` of `ring` on. The window starts at
/// `base`; its carry ticks `carry`. `pulse`: the width of a pulse (pulsed); `gap`, the shortest time
/// from an edge to the next step, the last one `last`. Returns the entries written, the first
/// time, the last edge, and the steps nudged later (closer than `gap`)
#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn run<W: Slot>(
    ring: &mut [W],
    mut slot: u32,
    lane: &mut Lane,
    carry: u32,
    base: u32,
    horizon: u32,
    cap: u32,
    pulsed: bool,
    pulse: u32,
    gap: u32,
    mut last: u32,
) -> (u32, u32, u32, u32) {
    let mask = (ring.len() as u32).wrapping_sub(1);
    let per_step = if pulsed { 2 } else { 1 };
    let (mut written, mut first, mut nudged) = (0u32, 0u32, 0u32);
    let (mut phase, mut rate, inc) = (lane.dda.phase, lane.dda.rate, lane.dda.rate_inc);
    let mut remaining = lane.dda.remaining;
    let mut tick = lane.tick;
    let end = horizon.min(tick.saturating_add(BATCH_TICKS));
    // A step at `rel` counts from the window's start: later if too close to the edge before it
    macro_rules! emit {
        ($rel:expr) => {{
            let mut t = base.wrapping_add($rel);
            if (t.wrapping_sub(last) as i32) < gap as i32 {
                t = last.wrapping_add(gap);
                nudged += 1;
            }
            if written == 0 {
                first = t;
            }
            if let Some(entry) = ring.get_mut((slot & mask) as usize) {
                *entry = W::of(t);
            }
            slot = slot.wrapping_add(1);
            last = t;
            if pulsed {
                last = t.wrapping_add(pulse);
                if let Some(entry) = ring.get_mut((slot & mask) as usize) {
                    *entry = W::of(last);
                }
                slot = slot.wrapping_add(1);
            }
            written += per_step;
            remaining -= 1;
        }};
    }
    if let Some(rel) = lane.pending.take() {
        emit!(rel);
    }
    // The carry ticks: a step where the phase carries
    if remaining > 0 && written + per_step <= cap {
        let stop = end.min(carry);
        while tick < stop {
            tick += 1;
            let r = rate;
            rate = rate.wrapping_add(inc);
            let (p, carried) = phase.overflowing_add(r);
            phase = p;
            if carried {
                emit!((tick << COUNT_BITS).wrapping_sub(fraction(p, r)));
                if remaining == 0 || written + per_step > cap {
                    break;
                }
            }
        }
    }
    // After them: what is pending, one per tick (where the phase carries, at its start otherwise)
    if tick >= carry {
        while remaining > 0 && tick < end && written + per_step <= cap {
            tick += 1;
            let r = rate;
            rate = rate.wrapping_add(inc);
            let (p, carried) = phase.overflowing_add(r);
            phase = p;
            let q = match carried {
                true => fraction(p, r),
                false => COUNTS_PER_TICK - 1,
            };
            emit!((tick << COUNT_BITS).wrapping_sub(q));
        }
    }
    lane.dda.phase = phase;
    lane.dda.rate = rate;
    lane.dda.remaining = remaining;
    lane.tick = tick;
    (written, first, last, nudged)
}

/// Runs a lane up to its first step, [PRIME_TICKS] ticks at most: the time of that step from the
/// window's start, kept pending (see [StreamEngine::open_window])
fn prime(lane: &mut Lane, carry: u32) -> Option<u32> {
    while lane.tick < PRIME_TICKS && lane.dda.remaining > 0 {
        lane.tick += 1;
        let r = lane.dda.rate;
        lane.dda.rate = r.wrapping_add(lane.dda.rate_inc);
        let (p, carried) = lane.dda.phase.overflowing_add(r);
        lane.dda.phase = p;
        let q = match (carried, lane.tick > carry) {
            (true, _) => fraction(p, r),
            (false, true) => COUNTS_PER_TICK - 1,
            (false, false) => continue,
        };
        let rel = (lane.tick << COUNT_BITS).wrapping_sub(q);
        lane.pending = Some(rel);
        return Some(rel);
    }
    None
}

/// `n` slots of `ring` from `start` on (wrapping), `by` counts later
#[inline(always)]
fn delay<W: Slot>(ring: &mut [W], start: u32, n: u32, by: u32) {
    let mask = (ring.len() as u32).wrapping_sub(1);
    for k in 0..n {
        if let Some(entry) = ring.get_mut((start.wrapping_add(k) & mask) as usize) {
            *entry = W::of(entry.time().wrapping_add(by));
        }
    }
}

/// The engine and the board's hardware (see the module)
pub struct StreamEngine<H: StreamHw> {
    pub(crate) hw: H,
    streams: [Stream; MOTORS],
    window: Window,
    /// A window is being produced
    open: bool,
    /// Its steps are all written: it closes (its delayed tool changes, then the executor)
    complete: bool,
    /// The executor had no window to give (no plan, or a watched one)
    exhausted: bool,
    /// A train plays: the interrupt comes back
    running: bool,
    /// Where the next window starts (counts)
    cursor: u32,
    /// The time of the newest output queued
    t_out: u32,
    /// The outputs, with their time, oldest first
    fifo: [(u32, Output); OUTPUT_SLOTS],
    fifo_head: u8,
    fifo_len: u8,
    /// The outputs queued so far, and written so far (wrapping)
    placed: u32,
    applied: u32,
    /// Per motor, the output its steps wait for (its driver changed): written once [Self::applied]
    /// reaches it
    fence: [u32; MOTORS],
    pub(crate) stats: EngineStats,
    /// The tests of the step times: where the time line shifted later, and by how much (the
    /// windows stretched, the underruns, the trains started)
    #[cfg(test)]
    pub(crate) shifts: std::vec::Vec<(u32, u32)>,
    /// The tests of the outputs: each one, and when the interrupt wrote it
    #[cfg(test)]
    pub(crate) log: std::vec::Vec<(u32, Output)>,
}

impl<H: StreamHw> StreamEngine<H> {
    const LEN: u32 = H::LEN as u32;
    const MASK: u32 = Self::LEN - 1;
    const PULSED: bool = matches!(H::MODE, StepPulseMode::Pulsed);
    const PER_STEP: u32 = if Self::PULSED { 2 } else { 1 };
    const CHECKS: () = {
        assert!(H::LEN.is_power_of_two() && H::LEN >= 2 * BATCH_ENTRIES as usize, "the rings: a power of two, two batches at least");
        assert!(
            Self::LEN - 2 >= Self::PER_STEP * (REFILL_TICKS + MARGIN_TICKS + 4),
            "the rings: the steps of a motor between two interrupts, a step per tick"
        );
        assert!(
            (HORIZON_TICKS + START_TICKS) * COUNTS_PER_TICK < hwa::step_streams::guard(Width::Half),
            "a time in a ring is less than the guard of a 16-bit timer ahead"
        );
        assert!(H::LEAD <= (PRIME_TICKS - 2) * COUNTS_PER_TICK, "the first steps after a driver change found within PRIME_TICKS");
        assert!(MARGIN_TICKS * COUNTS_PER_TICK < H::LEAD, "the steps after a driver change written by the interrupt of its output");
        assert!(MARGIN_TICKS < START_TICKS, "a train starts ahead of the margin");
        assert!(REFILL_ENTRIES >= MOTORS as u32 * BATCH_ENTRIES, "every motor a batch per interrupt");
    };

    pub const fn new() -> Self {
        #[allow(clippy::let_unit_value)]
        let _ = Self::CHECKS;
        Self {
            hw: H::NEW,
            streams: [PARKED; MOTORS],
            window: Window {
                lanes: [NO_LANE; MOTORS],
                len: 0,
                carry: 0,
                base: 0,
            },
            open: false,
            complete: false,
            // Set by every start (zero: the static in `.bss`)
            exhausted: false,
            running: false,
            cursor: 0,
            t_out: 0,
            fifo: [(0, NO_OUTPUT); OUTPUT_SLOTS],
            fifo_head: 0,
            fifo_len: 0,
            placed: 0,
            applied: 0,
            fence: [0; MOTORS],
            stats: EngineStats {
                starts: 0,
                entries: 0,
                stretched: 0,
                stretched_clocks: 0,
                nudged: 0,
                underruns: 0,
                early_outputs: 0,
                parks: 0,
                ticks: 0,
                produce_counts: 0,
                late_arms: 0,
                rearms: 0,
                #[cfg(all(feature = "motion-metrics", not(test)))]
                irqs: 0,
                #[cfg(all(feature = "motion-metrics", not(test)))]
                irq_us: 0,
                #[cfg(all(feature = "motion-metrics", not(test)))]
                irq_max_us: 0,
            },
            #[cfg(test)]
            shifts: std::vec::Vec::new(),
            #[cfg(test)]
            log: std::vec::Vec::new(),
        }
    }

    /// The engine's interrupt: its event (an output due, a refill), or pended (plans queued, the
    /// step ticker handing them back)
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    pub fn irq(&mut self, timer: &SoftTimer) {
        #[cfg(all(feature = "motion-metrics", not(test)))]
        let entry = super::motion_metrics::now_us();
        self.serve(timer);
        #[cfg(all(feature = "motion-metrics", not(test)))]
        {
            let busy = super::motion_metrics::now_us().saturating_sub(entry) as u32;
            self.stats.irqs = self.stats.irqs.wrapping_add(1);
            self.stats.irq_us = self.stats.irq_us.wrapping_add(busy);
            self.stats.irq_max_us = self.stats.irq_max_us.max(busy);
        }
    }

    #[inline(always)]
    fn serve(&mut self, timer: &SoftTimer) {
        if !self.running && !self.start(timer) {
            return;
        }
        let begin = self.hw.now();
        self.park_dry();
        let mut hold = self.apply_due(timer, begin);
        let mut budget = REFILL_ENTRIES;
        let mut cut = false;
        for round in 0..SERVE_ROUNDS {
            if round > 0 {
                self.park_dry();
            }
            cut = self.produce(timer, &mut budget);
            // The outputs due meanwhile: the steps that waited for them go on
            let applied = self.applied;
            hold = self.apply_due(timer, self.hw.now());
            if cut || self.applied == applied {
                break;
            }
        }
        let now = self.hw.now();
        self.stats.produce_counts = self.stats.produce_counts.wrapping_add(now.wrapping_sub(begin));
        if !cut && self.finished(now) && self.stop(timer) {
            return;
        }
        let refill = now.wrapping_add(match cut {
            true => SHORT_COUNTS,
            false => REFILL_TICKS << COUNT_BITS,
        });
        let mut next = match self.front() {
            Some(t) if before(t, refill) => t,
            _ => refill,
        };
        if self.exhausted && !self.open && before(self.cursor, next) {
            // The plans ran out: the motion stops when the last window ends, unless one comes
            next = later(self.cursor, now);
        }
        if let Some(hold) = hold {
            // An output due, held by a step not played yet: when it played, or is surely missed
            next = later(next, hold);
            if before(refill, next) {
                next = refill;
            }
        }
        self.hw.set_event(Some(next));
    }

    /// Pended while stopped: a train starts if there is something to play; the step ticker takes
    /// the watched plans; or nobody steps. Returns whether it started
    fn start(&mut self, timer: &SoftTimer) -> bool {
        let hw = &mut self.hw;
        let go = timer.with(|ex| {
            if ex.mode != StepMode::Engine {
                return false;
            }
            if ex.ticker == TickerState::Off || !ex.has_work() {
                // Paused (parked: the plans wait for the stepping to resume), or nothing queued
                ex.mode = StepMode::Idle;
                ex.notify();
                return false;
            }
            if ex.next_is_watched() {
                Self::hand_over(hw, ex);
                return false;
            }
            true
        });
        if !go {
            return false;
        }
        // Every motor parked at the level of its pin (the step ticker may have moved them)
        let levels = self.hw.steps_to_timer();
        let now = self.hw.now();
        for (m, stream) in self.streams.iter_mut().enumerate() {
            *stream = Stream {
                w: self.hw.read_index(m),
                streaming: false,
                last: now,
                high: levels & (1 << m) != 0,
            };
        }
        self.cursor = now;
        self.t_out = now;
        self.fence = [self.applied; MOTORS];
        self.running = true;
        self.exhausted = true;
        self.stats.starts += 1;
        true
    }

    /// The step ticker runs the watched plans, from the GPIO (every motor parked)
    fn hand_over(hw: &mut H, ex: &mut StepPlanExecutor) {
        hw.steps_to_gpio();
        ex.mode = StepMode::Tick;
        ex.ticker = TickerState::Running;
        super::motion_metrics::ticker_resumed();
        <hwa::Contract as hwa::HwiContract>::resume_ticker();
    }

    /// Everything played: no window, no output, every motor parked, the executor had nothing, and
    /// the time of the last window is over
    #[inline]
    fn finished(&self, now: u32) -> bool {
        self.exhausted
            && !self.open
            && self.fifo_len == 0
            && self.streams.iter().all(|stream| !stream.streaming)
            && !before(now, self.cursor)
    }

    /// The train ends: the step ticker takes the watched plans, or nobody steps. Not if plans came
    /// meanwhile. Returns whether it ended
    fn stop(&mut self, timer: &SoftTimer) -> bool {
        let hw = &mut self.hw;
        let ended = timer.with(|ex| {
            if ex.ticker != TickerState::Off && ex.next_is_watched() {
                Self::hand_over(hw, ex);
                return true;
            }
            if ex.ticker != TickerState::Off && ex.has_work() {
                return false;
            }
            ex.mode = StepMode::Idle;
            ex.notify();
            true
        });
        if ended {
            self.hw.set_event(None);
            self.running = false;
        }
        ended
    }

    /// The slot the hardware of `motor` loads next, as an index of the stream `w` refers to: the
    /// guard's at most (the slot after it, once loaded)
    #[inline(always)]
    fn read_abs(&self, motor: usize, w: u32) -> u32 {
        let reference = w.wrapping_add(1);
        reference.wrapping_sub(reference.wrapping_sub(self.hw.read_index(motor)) & Self::MASK)
    }

    /// The entries the ring of `motor` takes now (its guard after them). The slots still to load
    /// (the guard's included) stay fewer than the ring's: as many would read as none ([Self::read_abs])
    #[inline(always)]
    fn room(&self, motor: usize) -> u32 {
        match self.streams.get(motor) {
            Some(stream) if stream.streaming => {
                // Slots `read..w` before the guard (−1: the guard loaded, `read` past it)
                let queued = stream.w.wrapping_sub(self.read_abs(motor, stream.w)) as i32;
                (Self::LEN as i32 - 2 - queued).clamp(0, Self::LEN as i32 - 1) as u32
            }
            _ => Self::LEN - 1,
        }
    }

    /// The steps of `motor` wait for the output of its driver
    #[inline(always)]
    fn fenced(&self, motor: usize) -> bool {
        self.fence.get(motor).is_some_and(|fence| (self.applied.wrapping_sub(*fence) as i32) < 0)
    }

    /// The motors that ran out of steps (their guard loaded) are parked; those whose compare matched
    /// no time are armed again ([Self::rearm_missed])
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn park_dry(&mut self) {
        let now = self.hw.now();
        for m in 0..MOTORS {
            let Some(stream) = self.streams.get(m).copied() else {
                continue;
            };
            if !stream.streaming {
                continue;
            }
            let read = self.read_abs(m, stream.w);
            if read == stream.w.wrapping_add(1) {
                self.hw.park(m, stream.high && !Self::PULSED);
                if let Some(stream) = self.streams.get_mut(m) {
                    stream.w = read;
                    stream.streaming = false;
                }
                self.stats.parks = self.stats.parks.wrapping_add(1);
            } else if self.behind(m, now).is_some_and(|behind| behind > MISSED_COUNTS) {
                self.rearm_missed(m, read, stream);
            }
        }
    }

    /// How far behind the counter (`now`) the compare of `motor` is, when it is not ahead of it.
    /// A time of a ring is never half the counter's range ahead, nor its guard (loaded, the motor
    /// parks at the next interrupt)
    #[inline(always)]
    fn behind(&self, motor: usize, now: u32) -> Option<u32> {
        let compare = self.hw.compare(motor);
        let (behind, half) = match H::WIDTH[motor] {
            Width::Half => (now.wrapping_sub(compare) & 0xFFFF, 1u32 << 15),
            Width::Word => (now.wrapping_sub(compare), 1u32 << 31),
        };
        (behind < half).then_some(behind)
    }

    /// The earliest time a motor streaming has not played at `now`: its compare, not ahead of the
    /// counter (it matched no time, or its stream is loading the next one)
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn unplayed(&self, now: u32) -> Option<u32> {
        let mut earliest = None::<u32>;
        for (m, stream) in self.streams.iter().enumerate() {
            if !stream.streaming {
                continue;
            }
            if let Some(behind) = self.behind(m, now) {
                let t = now.wrapping_sub(behind);
                earliest = Some(earliest.map_or(t, |e| if before(t, e) { t } else { e }));
            }
        }
        earliest
    }

    /// A motor still streaming whose compare is [MISSED_COUNTS] behind the counter matched no time:
    /// it would wait a whole turn of the counter. Its compare goes [ARM_COUNTS] ahead, and what it
    /// has queued (`read` on, its guard's included) later by as much, the time line of the window
    /// and the outputs queued with it. Its steps are late, none lost. Behind a compare the stream
    /// does not load: nothing plays meanwhile
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn rearm_missed(&mut self, m: usize, read: u32, stream: Stream) {
        let now = self.hw.now();
        let Some(behind) = self.behind(m, now) else {
            return;
        };
        // The time missed (the compare of a 16-bit timer, its low half)
        let missed = now.wrapping_sub(behind);
        let shift = self.arm(m, read, stream.w.wrapping_sub(read).wrapping_add(1), missed, false);
        if let Some(stream) = self.streams.get_mut(m) {
            stream.last = stream.last.wrapping_add(shift);
        }
        match self.open {
            true => self.window.base = self.window.base.wrapping_add(shift),
            false => self.cursor = self.cursor.wrapping_add(shift),
        }
        // The outputs queued, as much later: none before the steps it delayed (a driver change after
        // them would play them the other way round). The steps after an output wait for it
        for k in 0..self.fifo_len as usize {
            if let Some(entry) = self.fifo.get_mut((self.fifo_head as usize + k) % OUTPUT_SLOTS) {
                entry.0 = entry.0.wrapping_add(shift);
            }
        }
        if self.fifo_len > 0 {
            self.t_out = self.t_out.wrapping_add(shift);
        }
        self.stats.rearms += 1;
        self.stats.stretched_clocks = self.stats.stretched_clocks.wrapping_add(shift);
        #[cfg(test)]
        self.shifts.push((missed.wrapping_add(shift), shift));
    }

    /// Writes `first` into the compare of `motor` (and unparks it, with `unpark`), [ARM_COUNTS]
    /// ahead of the counter at least: when it is not, it goes later, and the `n` slots of the ring
    /// from `start` on (the times after it, its guard's included) with it. Returns how much later.
    /// The check of the counter and the write with nothing in between (a critical section): an
    /// interrupt of a higher level (Z's) between them would leave the time past, and the stream
    /// waiting a whole turn of the counter
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn arm(&mut self, motor: usize, start: u32, n: u32, first: u32, unpark: bool) -> u32 {
        let mut shift = 0u32;
        // What delaying the slots took the last time (counts): the next time, about as long
        let mut writing = 0u32;
        for tries in (0..ARM_TRIES).rev() {
            let at = first.wrapping_add(shift);
            let hw = &mut self.hw;
            let late = critical_section::with(|_| {
                let soon = hw.now().wrapping_add(ARM_COUNTS);
                // Out of tries, written anyway: the interrupt arms it again if it matches no time
                if tries > 0 && before(at, soon) {
                    return Some(soon);
                }
                hw.set_compare(motor, at);
                if unpark {
                    hw.unpark(motor);
                }
                None
            });
            let Some(soon) = late else {
                break;
            };
            let by = soon.wrapping_add(writing).wrapping_sub(at);
            let begin = self.hw.now();
            match self.hw.ring(motor) {
                Ring::Half(ring) => delay(ring, start, n, by),
                Ring::Word(ring) => delay(ring, start, n, by),
            }
            writing = self.hw.now().wrapping_sub(begin);
            shift = shift.wrapping_add(by);
        }
        shift
    }

    /// Writes the rings up to the horizon: the windows of the executor, one after another, with
    /// `budget` entries at most. Returns whether the budget ran out first (the interrupt comes back
    /// at once)
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn produce(&mut self, timer: &SoftTimer, budget: &mut u32) -> bool {
        loop {
            if !self.open {
                let now = self.hw.now();
                let horizon = now.wrapping_add(HORIZON_TICKS << COUNT_BITS);
                if (OUTPUT_SLOTS - self.fifo_len as usize) < RENDER_OUTPUTS
                    || (!self.exhausted && !before(self.cursor, horizon))
                    || !self.open_window(timer, !before(now, self.cursor))
                {
                    return false;
                }
            }
            if !self.complete {
                match self.produce_lanes(budget) {
                    (_, true) => return true,
                    (false, false) => return false,
                    (true, false) => self.complete = true,
                }
            }
            if !self.close_window(timer) {
                return false;
            }
        }
    }

    /// The next window of the executor, started: its outputs queued. Returns whether there was one.
    /// None, and the windows played (`stop`): the motion stops
    fn open_window(&mut self, timer: &SoftTimer, stop: bool) -> bool {
        let mut ddas = [DdaLane::default(); MOTORS];
        let mut outputs = [NO_OUTPUT; RENDER_OUTPUTS];
        let (begin, n) = timer.with(|ex| {
            let begin = ex.begin_window(&mut ddas, stop);
            let n = (ex.render_outputs.len as usize).min(RENDER_OUTPUTS);
            outputs[..n].copy_from_slice(&ex.render_outputs.outputs[..n]);
            (begin, n)
        });
        let WindowBegin::Window(len, carry, changed) = begin else {
            // The motion stops where the last window ended (the laser off in M4, the delayed tool
            // changes)
            self.place(timer, self.cursor, &outputs[..n]);
            self.exhausted = true;
            return false;
        };
        let mut base = self.cursor;
        if self.exhausted {
            // A new stretch of the train: ahead of the counter, after what still plays
            let start = self.hw.now().wrapping_add(START_TICKS << COUNT_BITS);
            if before(base, start) {
                #[cfg(test)]
                self.shifts.push((start, start.wrapping_sub(base)));
                base = start;
            }
        }
        self.exhausted = false;
        let mut window = Window {
            lanes: [NO_LANE; MOTORS],
            len: len.min(MOTORS) as u8,
            carry,
            base,
        };
        for (lane, dda) in window.lanes.iter_mut().zip(ddas.iter()).take(window.len as usize) {
            *lane = Lane {
                dda: *dda,
                count: dda.remaining,
                ..NO_LANE
            };
        }
        // The outputs with the start of the window, after those queued
        let mut at = match self.fifo_len {
            0 => base,
            _ => later(base, self.t_out),
        };
        if changed != 0 && n > 0 {
            // The motors whose driver changes: the output LEAD before their first step (found
            // within PRIME_TICKS, or later) when it is before the start, and after their last edge
            let mut first = PRIME_TICKS << COUNT_BITS;
            let mut stepping = false;
            for lane in window.lanes.iter_mut().take(window.len as usize) {
                if changed & (1 << lane.dda.motor) != 0 {
                    stepping = true;
                    if let Some(rel) = prime(lane, carry) {
                        first = first.min(rel);
                    }
                }
            }
            let lead = base.wrapping_add(first).wrapping_sub(H::LEAD);
            at = match before(lead, base) {
                true => lead,
                false => base,
            };
            if self.fifo_len > 0 {
                at = later(at, self.t_out);
            }
            for (m, stream) in self.streams.iter().enumerate() {
                if changed & (1 << m) != 0 && stream.streaming {
                    at = later(at, stream.last.wrapping_add(1));
                }
            }
            let room = base.wrapping_add(first).wrapping_sub(at) as i32;
            if stepping && room < H::LEAD as i32 {
                let shift = (H::LEAD as i32 - room) as u32;
                window.base = window.base.wrapping_add(shift);
                self.stats.stretched += 1;
                self.stats.stretched_clocks = self.stats.stretched_clocks.wrapping_add(shift);
                #[cfg(test)]
                self.shifts.push((window.base, shift));
            }
        }
        self.place(timer, at, &outputs[..n]);
        for (m, fence) in self.fence.iter_mut().enumerate() {
            if changed & (1 << m) != 0 {
                *fence = self.placed;
            }
        }
        self.window = window;
        self.open = true;
        self.complete = false;
        true
    }

    /// The lanes of the window, each up to the horizon (`budget` entries at most, a share per
    /// lane). Returns whether every step of the window is written, and whether a share or the
    /// budget ran out first (the interrupt comes back at once)
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn produce_lanes(&mut self, budget: &mut u32) -> (bool, bool) {
        let len = self.window.len as usize;
        let share = (REFILL_ENTRIES / (len.max(1) as u32)).max(BATCH_ENTRIES);
        let (mut done, mut cut) = (true, false);
        for i in 0..len {
            let mut quota = share.min(*budget);
            while let Some(lane) = self.window.lanes.get(i).copied() {
                let m = lane.dda.motor as usize;
                if lane.dda.remaining == 0 || self.fenced(m) {
                    break;
                }
                let next = match lane.pending {
                    Some(rel) => rel,
                    None => lane.tick << COUNT_BITS,
                };
                // Ahead of the counter, or the time line shifts later from here
                let now = self.hw.now();
                let soon = now.wrapping_add(MARGIN_TICKS << COUNT_BITS);
                let at = self.window.base.wrapping_add(next);
                if before(at, soon) {
                    let shift = soon.wrapping_sub(at);
                    self.window.base = self.window.base.wrapping_add(shift);
                    self.stats.underruns += 1;
                    self.stats.stretched_clocks = self.stats.stretched_clocks.wrapping_add(shift);
                    #[cfg(test)]
                    self.shifts.push((soon, shift));
                }
                let ahead = now.wrapping_add(HORIZON_TICKS << COUNT_BITS).wrapping_sub(self.window.base) as i32;
                let horizon = (ahead.max(0) as u32) >> COUNT_BITS;
                if horizon <= lane.tick && lane.pending.is_none() {
                    break;
                }
                let room = self.room(m);
                let cap = quota.min(BATCH_ENTRIES).min(room);
                if cap < Self::PER_STEP {
                    // The ring full, or the share of the interrupt spent
                    cut |= room >= Self::PER_STEP;
                    break;
                }
                let (written, ticks) = self.batch(i, horizon, cap);
                *budget -= written;
                quota -= written;
                self.stats.ticks = self.stats.ticks.wrapping_add(ticks);
                if written == 0 && ticks == 0 {
                    break;
                }
            }
            if self.window.lanes.get(i).is_some_and(|lane| lane.dda.remaining > 0) {
                done = false;
            }
        }
        (done, cut && !done)
    }

    /// One batch of lane `i` (see [run]), committed: its guard after it, and its first time
    /// straight into the compare of a motor parked (unparked), or that ran dry meanwhile. Returns
    /// the entries written and the ticks run
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn batch(&mut self, i: usize, horizon: u32, cap: u32) -> (u32, u32) {
        let (carry, base) = (self.window.carry, self.window.base);
        let Some(lane) = self.window.lanes.get_mut(i) else {
            return (0, 0);
        };
        let m = lane.dda.motor as usize % MOTORS;
        let Some(stream) = self.streams.get(m).copied() else {
            return (0, 0);
        };
        let (pulse, gap, guard) = (H::PULSE[m], H::MIN_GAP[m], H::GUARD[m]);
        // A parked motor: its first time in the compare, the rest from the slot it loads next on
        let (start, last) = match stream.streaming {
            false => (stream.w.wrapping_sub(1), base.wrapping_sub(LONG_AGO)),
            true => (stream.w, stream.last),
        };
        let tick = lane.tick;
        let (written, first, last) = match self.hw.ring(m) {
            Ring::Half(ring) => {
                let (written, first, last, nudged) =
                    run(ring, start, lane, carry, base, horizon, cap, Self::PULSED, pulse, gap, last);
                if let Some(entry) = ring.get_mut((start.wrapping_add(written) & Self::MASK) as usize) {
                    *entry = u16::of(last.wrapping_add(guard));
                }
                self.stats.nudged = self.stats.nudged.wrapping_add(nudged);
                (written, first, last)
            }
            Ring::Word(ring) => {
                let (written, first, last, nudged) =
                    run(ring, start, lane, carry, base, horizon, cap, Self::PULSED, pulse, gap, last);
                if let Some(entry) = ring.get_mut((start.wrapping_add(written) & Self::MASK) as usize) {
                    *entry = u32::of(last.wrapping_add(guard));
                }
                self.stats.nudged = self.stats.nudged.wrapping_add(nudged);
                (written, first, last)
            }
        };
        let ticks = lane.tick.wrapping_sub(tick);
        if written == 0 {
            return (0, ticks);
        }
        // The first time straight into the compare: a motor parked, or one that loaded the old
        // guard (it ran dry while the batch was written)
        let arm = !stream.streaming
            || (self.read_abs(m, stream.w) == stream.w.wrapping_add(1)
                && self.hw.compare(m) != compared(H::WIDTH[m], first));
        let mut last = last;
        if arm {
            // Ahead of the counter now that the batch is written, or the batch goes later (and the
            // time line of the window with it): nothing plays it meanwhile, the stream waits for
            // this compare
            let shift = self.arm(m, start, written + 1, first, !stream.streaming);
            if shift != 0 {
                last = last.wrapping_add(shift);
                self.window.base = self.window.base.wrapping_add(shift);
                self.stats.late_arms += 1;
                self.stats.underruns += 1;
                self.stats.stretched_clocks = self.stats.stretched_clocks.wrapping_add(shift);
                #[cfg(test)]
                self.shifts.push((first.wrapping_add(shift), shift));
            }
        }
        if let Some(stream) = self.streams.get_mut(m) {
            stream.w = start.wrapping_add(written);
            stream.streaming = true;
            stream.last = last;
            stream.high ^= !Self::PULSED && written & 1 != 0;
        }
        self.stats.entries = self.stats.entries.wrapping_add(written);
        (written, ticks)
    }

    /// Every step of the window is written: its delayed tool changes due within it, then the
    /// executor frees its slot. Returns whether it closed (the FIFO had room)
    fn close_window(&mut self, timer: &SoftTimer) -> bool {
        let window = self.window;
        let lanes = window.lanes.get(..window.len as usize).unwrap_or(&[]);
        // Its last tick: a step of the last lane to end, or the one after its carry ticks
        let ticks = lanes.iter().fold(window.carry + 1, |ticks, lane| ticks.max(lane.tick));
        loop {
            if (OUTPUT_SLOTS - self.fifo_len as usize) < RENDER_OUTPUTS {
                return false;
            }
            let mut outputs = [NO_OUTPUT; RENDER_OUTPUTS];
            let popped = timer.with(|ex| {
                let tick = ex.pop_delayed(ticks)?;
                let n = (ex.render_outputs.len as usize).min(RENDER_OUTPUTS);
                outputs[..n].copy_from_slice(&ex.render_outputs.outputs[..n]);
                Some((tick, n))
            });
            let Some((tick, n)) = popped else {
                break;
            };
            // Before the steps of that tick
            self.place(timer, window.base.wrapping_add((tick - 1) << COUNT_BITS), &outputs[..n]);
        }
        let mut steps = [0u32; MOTORS];
        for lane in lanes {
            if let Some(count) = steps.get_mut(lane.dda.motor as usize) {
                *count += lane.count;
            }
        }
        timer.with(|ex| ex.end_window(ticks, steps));
        self.cursor = window.base.wrapping_add(ticks << COUNT_BITS);
        self.open = false;
        self.complete = false;
        true
    }

    /// Queues `outputs` at time `at` (not before the outputs queued: the FIFO stays in order)
    fn place(&mut self, timer: &SoftTimer, at: u32, outputs: &[Output]) {
        let at = match self.fifo_len {
            0 => at,
            _ => later(at, self.t_out),
        };
        for output in outputs {
            self.placed = self.placed.wrapping_add(1);
            if self.fifo_len as usize == OUTPUT_SLOTS {
                self.stats.early_outputs += 1;
                self.applied = self.applied.wrapping_add(1);
                timer.with(|ex| ex.apply_output(*output));
                continue;
            }
            let slot = (self.fifo_head as usize + self.fifo_len as usize) % OUTPUT_SLOTS;
            if let Some(entry) = self.fifo.get_mut(slot) {
                *entry = (at, *output);
                self.fifo_len += 1;
            }
        }
        if !outputs.is_empty() {
            self.t_out = at;
        }
    }

    /// The time of the oldest output
    #[inline(always)]
    fn front(&self) -> Option<u32> {
        match self.fifo_len {
            0 => None,
            _ => self.fifo.get(self.fifo_head as usize).map(|entry| entry.0),
        }
    }

    /// Writes the outputs due at `now`, in one critical section. Returns when the interrupt comes
    /// back for those held by a step not played yet, if any
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn apply_due(&mut self, timer: &SoftTimer, now: u32) -> Option<u32> {
        let mut due = 0usize;
        // A step not played yet, before its time: the outputs from it on wait (a driver changed
        // before the step before it would play it the other way round). Its stream loads the next
        // time within a count, or it matched no time: armed again once it is MISSED_COUNTS past
        let mut unplayed = None;
        let mut hold = None;
        while due < self.fifo_len as usize {
            let slot = (self.fifo_head as usize + due) % OUTPUT_SLOTS;
            let Some(&(at, _)) = self.fifo.get(slot) else {
                break;
            };
            if before(now, at) {
                break;
            }
            let first = *unplayed.get_or_insert_with(|| self.unplayed(now));
            if let Some(step) = first
                && !before(at, step)
            {
                hold = Some(step.wrapping_add(MISSED_COUNTS + 1));
                break;
            }
            due += 1;
        }
        if due == 0 {
            return hold;
        }
        let (fifo, head) = (&self.fifo, self.fifo_head as usize);
        #[cfg(test)]
        for k in 0..due {
            if let Some((_, output)) = fifo.get((head + k) % OUTPUT_SLOTS) {
                self.log.push((now, *output));
            }
        }
        timer.with(|ex| {
            for k in 0..due {
                if let Some((_, output)) = fifo.get((head + k) % OUTPUT_SLOTS) {
                    ex.apply_output(*output);
                }
            }
        });
        self.fifo_head = ((head + due) % OUTPUT_SLOTS) as u8;
        self.fifo_len -= due as u8;
        self.applied = self.applied.wrapping_add(due as u32);
        hold
    }
}

cfg_if::cfg_if! {
    if #[cfg(step_streams)] {
        use super::motion_step_plan_executor::STEP_DRIVER;

        /// The board's step streams
        type StreamsHw = <hwa::Contract as hwa::HwiContract>::StepStreams;

        const _: () = assert!(
            <hwa::Contract as hwa::HwiContract>::TICKER_STOPS_WHEN_IDLE,
            "step-engine-dma: the step ticker only runs the watched plans (TICKER_STOPS_WHEN_IDLE)"
        );
        const _: () = assert!(
            hwa::CoordSel::all_axis().bits() as u16 & !hwa::step_engine::MOTOR_BITS == 0,
            "step-engine-dma: the step streams drive the motors of E, X, Y and Z only"
        );
        const _: () = assert!(
            <hwa::Contract as hwa::HwiContract>::STEP_PLANNER_CLOCK_FREQUENCY > 0,
            "step-engine-dma: the step clock"
        );
        #[cfg(multi_extruder)]
        compile_error!("step-engine-dma: one extruder only (the step streams drive one E motor)");

        /// The engine of [STEP_DRIVER], reached by the engine's interrupt only
        struct EngineCell(core::cell::UnsafeCell<StreamEngine<StreamsHw>>);

        // SAFETY: only the engine's interrupt reaches it (`step_streams_irq`), which does not
        // preempt itself
        unsafe impl Sync for EngineCell {}

        static STEP_STREAMS: EngineCell = EngineCell(core::cell::UnsafeCell::new(StreamEngine::new()));

        /// Pends the engine's interrupt (see [StreamHw::pend])
        #[inline(always)]
        pub(crate) fn pend() {
            <StreamsHw as StreamHw>::pend();
        }

        /// The interrupt of the step streams (their event compare, or pended): the board's handler
        /// calls it once its flag is cleared
        #[unsafe(no_mangle)]
        #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
        pub extern "Rust" fn step_streams_irq() {
            // SAFETY: see `EngineCell`
            let engine = unsafe { &mut *STEP_STREAMS.0.get() };
            engine.irq(&STEP_DRIVER);
        }

        /// What the engine counted so far (`M800`)
        pub fn engine_stats() -> EngineStats {
            // SAFETY: the critical section excludes the engine's interrupt, the only writer
            critical_section::with(|_| unsafe { (*STEP_STREAMS.0.get()).stats })
        }

        /// Counts from zero again (`M800 S0`)
        #[cfg(feature = "motion-metrics")]
        pub fn reset_engine_stats() {
            // SAFETY: the critical section excludes the engine's interrupt, the only writer
            critical_section::with(|_| unsafe { (*STEP_STREAMS.0.get()).stats = EngineStats::default() })
        }
    }
}

#[cfg(test)]
mod stream_tests;
