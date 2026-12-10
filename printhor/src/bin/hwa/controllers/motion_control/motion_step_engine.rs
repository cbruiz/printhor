//! The renderer of the step engine (`step-engine-dma`, `isr_plan.md` Phase 3): the plans of the
//! step executor, played by a board's hardware DDA ([hwa::step_engine]).
//!
//! The renderer runs the ticks of the step executor ahead of time ([StepPlanExecutor::render_tick]:
//! the same DDA, the same steps as the step ticker, each where it is due within its tick) and
//! writes them as the entries of the ring the board's DMA plays:
//! - **Pieces.** A tick with steps starts a period ([Period]): its steps, then the ticks without
//!   any, up to the next one. The period being built (the *open piece*) is closed by the next tick
//!   with steps, and the encoder ([TrainEncoder]) writes its entries.
//! - **Within the tick.** Each step plays where the DDA's phase crossed it within its tick
//!   ([StepPlan::next_timed], a tick later: `1/64` of a tick, a few timer clocks), not at the tick:
//!   a step every 7.1 ticks plays every 7.1 ticks, not 7 and now and then 8. The open piece keeps
//!   the offset of its start in the tick (its *phase*): split at whole ticks from it, closed at the
//!   time of the next step. Steps of different motors closer than the shortest period with a step
//!   ([TrainEncoder::min_clocks]: a pulse, the entries of a direction change) step together (the
//!   later one early), or the later one waits (the period after it shorter): whichever moves it
//!   less, never more than that period (counted: [EngineStats::nudged]).
//! - **Outputs** ([Output]: the drivers, the tools) wait in a FIFO, stamped with the entry whose
//!   event (the compare interrupt of the engine, [StepEngine::irq]) writes them:
//!   - those after the steps of a tick: at the event of the period the tick starts;
//!   - those before them (a window starts): at the event of a step-less tail split off the period
//!     before, [TrainEncoder::LEAD_CLOCKS] before the steps (or that period's own event when it is
//!     too short to split);
//!   - those of a tick without steps: at the event of a step-less period split there.
//!
//!   A step never plays within [TrainEncoder::LEAD_CLOCKS] of an event before it (the time the
//!   interrupt takes to write its outputs): the period before the step is stretched otherwise
//!   (counted: [EngineStats::stretched]). Where the train writes the DIR pins
//!   ([TrainEncoder::DIRECTIONS_IN_TRAIN]) the directions need no event.
//! - **The end of the train.** Every refill ends with a STOP entry (no step, an event) and a
//!   guard. The timers play on while the interrupt renders (a tick rendered takes up to a tick),
//!   and the DMA loads each entry at the start of the one before: an entry is only written while
//!   the entries before it last [ROOM_TICKS] ticks at least, so the refill always writes its STOP
//!   before the DMA reaches what it has not written. Otherwise (the plans ran dry, or the renderer
//!   was late: an underrun) the train stops at the STOP, and the interrupt starts it again from
//!   entry 0 when there is something to play.
//! - **Refill marks.** An entry every [StepEngine::MARK_EVERY] carries an event: the interrupt
//!   writes the outputs due and refills the ring, [StepEngine::REFILL_WORK] units of work at
//!   most. The timers also raise it at the end of every entry without an event (see `NEVER`): it
//!   refills once [StepEngine::MARK_EVERY] entries are free, and goes on where a refill stopped.
//! - **A ring short of time.** A long open piece (steps far apart) is written in entries of
//!   [MAX_CLOCKS], the first once twice that is rendered. While the entries ahead of the DMA last
//!   less than [StepEngine::LONG_ROOM] (a train starting, the gap after a fast stretch), it is
//!   written in entries of [SHORT_TICKS] ticks instead: the refill would otherwise run out of room
//!   before its first entry, and a train starting slowly (its first steps milliseconds apart)
//!   would render all of them before its timers start.
//! - **Its cost.** The refill looks at the timers (the entry playing, the outputs due, the room)
//!   once per [QUOTA] units of work at most (a tick rendered or an entry written), as many as the
//!   room ahead of the DMA allows; the ticks that step nothing and write nothing are rendered in
//!   runs, in one critical section ([QUIET_PER_UNIT] per unit).
//! - **Underruns.** A train that ran dry starts again with [RESTART_BUDGET] entries written: the
//!   renderer, slower than the steps asked, falls behind fewer times (each one, a start).
//! - **Its interrupt is bounded**: [StepEngine::REFILL_WORK] units of work at most, a start
//!   included (the entries before its timers start and the refill after it share them). A start
//!   only does more to write what its train must last ([StepEngine::START_AHEAD]).
//! - **The watched plans** (homing, probing) are not rendered: the train ends before them, and the
//!   step ticker runs them (it reads the end-stops at every tick), then hands the plans back.
//!
//! Only the engine's interrupt reaches the renderer (the board's `StepEngineHw` included); the
//! executor, in a critical section per tick.
use super::motion_step_plan::SUBTICK_BITS;
#[cfg(doc)]
use super::motion_step_plan::StepPlan;
use super::motion_step_plan_executor::{NO_OUTPUT, Output, RENDER_OUTPUTS, SoftTimer, StepMode, TickerState};
use crate::hwa;
use hwa::step_engine::{MAX_CLOCKS, MOTOR_BITS, Period, StepEngineHw, TrainEncoder};

/// What the engine relies on: a tick rendered takes less than this many ticks (on the SKR, when it
/// ran this engine, less than half of one). The refill stops this long before the entry of an output (its event comes
/// on time)
const RENDER_TICKS: u32 = 2;

/// The ticks the entries before the one to write must last (from the one after the entry playing)
/// for the refill to write it: a tick rendered, an entry and the STOP written
const ROOM_TICKS: u32 = RENDER_TICKS + 1;

/// The units of work (a tick rendered or an entry written: each within [RENDER_TICKS] ticks) the
/// refill does at most before it looks at the timers again
const QUOTA: u32 = 8;

/// The ticks of a run that step nothing and defer no output (the plan's DDA alone: a fraction of
/// a tick rendered) that take a unit of work. A power of two
const QUIET_PER_UNIT: u32 = 4;

/// The ticks rendered at most in a run of quiet ones (one critical section): never more than one
/// split of a long open piece (see [StepEngine::quiet_ticks])
const QUIET_RUN: u32 = 64;

/// Entries written before the timers start a train: the longer, the later its first step (a
/// stall); the rest is written while it plays. As many more as it takes to last
/// [StepEngine::START_AHEAD]; fewer if the work of the interrupt runs out first
/// ([StepEngine::REFILL_WORK])
const START_BUDGET: u32 = 8;

/// Entries written before the timers start a train again after it ran dry (an underrun: the
/// steps already late): the longer, the more it plays before the renderer falls behind again.
/// As many as the work of the interrupt allows ([StepEngine::REFILL_WORK])
const RESTART_BUDGET: u32 = 4 * START_BUDGET;

/// While the ring is short of time ([StepEngine::LONG_ROOM]): the ticks rendered at most in a run
/// of quiet ones, and the length of the entries a long open piece is written in
const SHORT_TICKS: u32 = 4;

/// Outputs waiting for their event
const OUTPUT_SLOTS: usize = 32;

/// Closed pieces waiting to be written (a render closes three at most: a long quiet piece split,
/// and two by its last tick)
const PIECE_SLOTS: usize = 4;

/// A step-less period of `clocks`
const fn quiet(clocks: u32) -> Period {
    Period {
        steps: 0,
        clocks,
        dir_high: 0,
        dir_mask: 0,
    }
}

/// What the renderer counts
#[derive(Clone, Copy, Default, Debug)]
pub struct EngineStats {
    /// Trains started
    pub starts: u32,
    /// Entries written
    pub entries: u32,
    /// Periods stretched: an event too close to the step after it, or shorter than the encoder
    /// needs (a pulse, a direction change)
    pub stretched: u32,
    /// The clocks they were stretched by
    pub stretched_clocks: u32,
    /// Steps played off their time within the tick: closer to a step of another motor than the
    /// shortest period with a step (stepped with it, or after it)
    pub nudged: u32,
    /// Trains that reached their STOP with something left to play (the renderer late)
    pub underruns: u32,
    /// Outputs written before their time (the FIFO full)
    pub early_outputs: u32,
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

/// A period and its event
#[derive(Clone, Copy)]
struct Piece {
    period: Period,
    /// The outputs its event writes: the oldest unstamped ones of the FIFO. None: no event
    outputs: u8,
}

const NO_PIECE: Piece = Piece {
    period: quiet(0),
    outputs: 0,
};

/// The open piece
#[derive(Clone, Copy, PartialEq, Debug)]
enum Open {
    /// None: the train ended, or has not started
    None,
    /// Being built
    Building,
    /// The first piece of a train not started yet: its outputs are written at once
    LeadIn,
}

/// The renderer and the board's hardware (see the module)
pub struct StepEngine<H: StepEngineHw> {
    hw: H,
    encoder: H::Encoder,
    /// The hardware plays the train
    running: bool,
    /// The entry the next one is written to: where the STOP is
    next: u32,
    /// The last entry with an event (the refill marks)
    last_event: u32,
    /// The open piece
    open: Piece,
    open_state: Open,
    /// The closed pieces, oldest first
    pieces: [Piece; PIECE_SLOTS],
    piece_head: u8,
    piece_len: u8,
    /// The event of the oldest piece is written
    front_placed: bool,
    /// The outputs, with the entry of their event; the newest `unstamped` ones belong to pieces
    /// not written yet
    fifo: [(u32, Output); OUTPUT_SLOTS],
    fifo_head: u8,
    fifo_len: u8,
    unstamped: u8,
    /// When the open piece starts (timer clocks, wrapping)
    t_open: u32,
    /// Where the last entry written ends (timer clocks, wrapping: see [TrainEncoder::ends])
    t_written: u32,
    /// Where the open piece ends: so many clocks after the start of the next tick (the offset of
    /// its start in its tick, and the wait of a step nudged later)
    phase: u32,
    /// The last event with outputs, while a step after it may come too close
    t_event: Option<u32>,
    pub(crate) stats: EngineStats,
    /// The tests of a late renderer: the refills skipped (the interrupts still write the outputs
    /// and stop the train)
    #[cfg(test)]
    starve: u32,
    /// The tests of the step times: the time added to the train, where and how much: the periods
    /// stretched (at their end), the gaps of a train playing (the plans ran out: at their start)
    #[cfg(test)]
    stretches: std::vec::Vec<(u32, u32)>,
}

impl<H: StepEngineHw> StepEngine<H> {
    const LEN: u32 = <H::Encoder as TrainEncoder>::LEN as u32;
    const TICK: u32 = <H::Encoder as TrainEncoder>::TICK_CLOCKS;
    const ROOM: u32 = ROOM_TICKS * Self::TICK;
    /// The time of a unit of work (see [QUOTA])
    const UNIT: u32 = RENDER_TICKS * Self::TICK;
    /// Entries between two refill marks (events of the refill alone): an eighth of the ring
    /// (8 at least), so that the interrupt comes a few times per lap of the DMA
    const MARK_EVERY: u32 = match Self::LEN / 8 {
        n if n > 8 => n,
        _ => 8,
    };
    /// The units of work (an entry written, a tick rendered: see [QUIET_PER_UNIT]) a refill does
    /// at most while the train plays (the time of the interrupt at the highest priority): four
    /// marks (32 at least). The interrupts after it go on (one per entry, see `NEVER`)
    const REFILL_WORK: u32 = match Self::MARK_EVERY * 4 {
        n if n > 32 => n,
        _ => 32,
    };
    /// The entries a long open piece is written in while the ring is short of time
    const SHORT: u32 = SHORT_TICKS * Self::TICK;
    /// The time written ahead of the DMA below which the ring is short of it. A long open piece is
    /// written in entries of [MAX_CLOCKS] once twice that is rendered: a refill with less room
    /// than this could reach the STOP before (its quota counts half a tick per quiet tick)
    const LONG_ROOM: u32 = 2 * MAX_CLOCKS;
    /// The ticks of a run of quiet ones: one split of a long open piece at most
    const QUIET_RUN: u32 = {
        assert!(QUIET_PER_UNIT.is_power_of_two());
        match MAX_CLOCKS / Self::TICK {
            n if n < QUIET_RUN => n,
            _ => QUIET_RUN,
        }
    };
    const LEAD: u32 = <H::Encoder as TrainEncoder>::LEAD_CLOCKS;
    const OFFSET: u32 = <H::Encoder as TrainEncoder>::EVENT_OFFSET;
    /// What a train written before its timers start lasts at least: the refill that looks at
    /// them (the first entries played) still finds room for its work. Short entries (the steps
    /// of two motors apart within a tick, two entries per pulse) may need more than the budget
    const START_AHEAD: u32 = Self::ROOM + 2 * Self::UNIT;

    /// Where a step plays in its tick (timer clocks from its start): `at` of
    /// [StepPlan::next_timed], the middle of its 2⁻⁶ of a tick (the step due so much before the
    /// end of the tick it was found in, played a tick later)
    #[inline(always)]
    pub(crate) const fn sub_tick(at: u8) -> u32 {
        Self::TICK - (((2 * at as u32 + 1) * Self::TICK) >> (SUBTICK_BITS + 1))
    }
    const TRAIN_DIRS: bool = <H::Encoder as TrainEncoder>::DIRECTIONS_IN_TRAIN;

    pub const fn new() -> Self {
        Self {
            hw: H::NEW,
            encoder: <H::Encoder as TrainEncoder>::NEW,
            running: false,
            next: 0,
            last_event: 0,
            open: NO_PIECE,
            open_state: Open::None,
            pieces: [NO_PIECE; PIECE_SLOTS],
            piece_head: 0,
            piece_len: 0,
            front_placed: false,
            fifo: [(0, NO_OUTPUT); OUTPUT_SLOTS],
            fifo_head: 0,
            fifo_len: 0,
            unstamped: 0,
            t_open: 0,
            t_written: 0,
            phase: 0,
            t_event: None,
            stats: EngineStats {
                starts: 0,
                entries: 0,
                stretched: 0,
                stretched_clocks: 0,
                nudged: 0,
                underruns: 0,
                early_outputs: 0,
                #[cfg(all(feature = "motion-metrics", not(test)))]
                irqs: 0,
                #[cfg(all(feature = "motion-metrics", not(test)))]
                irq_us: 0,
                #[cfg(all(feature = "motion-metrics", not(test)))]
                irq_max_us: 0,
            },
            #[cfg(test)]
            starve: 0,
            #[cfg(test)]
            stretches: std::vec::Vec::new(),
        }
    }

    /// The engine's interrupt: an event of the train (`event`: its outputs, a refill mark, the
    /// STOP), or pended (plans queued, the step ticker handing them back)
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    pub fn irq(&mut self, timer: &SoftTimer, event: bool) {
        #[cfg(all(feature = "motion-metrics", not(test)))]
        let entry = super::motion_metrics::now_us();
        self.serve(timer, event);
        #[cfg(all(feature = "motion-metrics", not(test)))]
        {
            let busy = super::motion_metrics::now_us().saturating_sub(entry) as u32;
            self.stats.irqs = self.stats.irqs.wrapping_add(1);
            self.stats.irq_us = self.stats.irq_us.wrapping_add(busy);
            self.stats.irq_max_us = self.stats.irq_max_us.max(busy);
        }
    }

    #[inline(always)]
    fn serve(&mut self, timer: &SoftTimer, event: bool) {
        if !self.running {
            self.start(timer, false);
            return;
        }
        let active = self.active();
        // The outputs of the entry playing are due at its event (it may be before its steps)
        self.apply_due(timer, Self::due(active, event));
        if (active.wrapping_sub(self.next) as i32) >= 0 {
            // At the STOP (or its guard): the train ends, with what is left of it written
            self.hw.stop();
            self.running = false;
            self.apply_due(timer, self.next);
            let underrun = self.piece_len > 0 || self.open_state != Open::None;
            if underrun {
                self.stats.underruns += 1;
            }
            self.start(timer, underrun);
        } else if (Self::limit(active).wrapping_sub(self.next) as i32) >= Self::MARK_EVERY as i32 {
            // A mark's worth of the ring free: the refill. Not before: the timers raise the flag of
            // the event at the end of every entry without one too (see `NEVER`), an interrupt per
            // entry, with nothing to do but the outputs due
            #[cfg(test)]
            if self.starve > 0 {
                self.starve -= 1;
                return;
            }
            self.refill(timer, active, Self::REFILL_WORK, Self::REFILL_WORK);
        }
    }

    /// Where the refill stops writing, `active` playing: its STOP may go there, and the guard after
    /// it, one before the slot of the entry playing
    #[inline(always)]
    fn limit(active: u32) -> u32 {
        active.wrapping_add(Self::LEN - 2)
    }

    /// The entry playing: the hardware's index (modulo the ring) as the latest entry written that
    /// has it (the guard of the STOP at most)
    #[inline(always)]
    fn active(&self) -> u32 {
        let reference = self.next.wrapping_add(1);
        reference.wrapping_sub(reference.wrapping_sub(self.hw.active_index()) & (Self::LEN - 1))
    }

    /// The hardware stopped (`underrun`: the train ran dry): a train starts from entry 0 if there
    /// is something to play; the step ticker takes the watched plans; or nobody steps
    fn start(&mut self, timer: &SoftTimer, underrun: bool) {
        let fresh = self.piece_len == 0 && self.open_state == Open::None;
        let hw = &mut self.hw;
        let go = timer.with(|ex| {
            if ex.mode != StepMode::Engine {
                return false;
            }
            if fresh && ex.ticker == TickerState::Off {
                // Paused (parked): the plans wait for the stepping to resume
                ex.mode = StepMode::Idle;
                ex.notify();
                return false;
            }
            if fresh && ex.next_is_watched() {
                // The step ticker runs them, from the GPIO
                hw.steps_to_gpio();
                ex.mode = StepMode::Tick;
                ex.ticker = TickerState::Running;
                super::motion_metrics::ticker_resumed();
                <hwa::Contract as hwa::HwiContract>::resume_ticker();
                return false;
            }
            true
        });
        if !go {
            return;
        }
        // Every output stamped was written when the hardware stopped: none is close to a step
        self.t_event = None;
        self.next = 0;
        self.last_event = 0;
        self.hw.steps_to_timer();
        if fresh {
            // Between two periods (none being written): the pins may have changed meanwhile
            self.hw.sync(&mut self.encoder);
        }
        let budget = match underrun {
            true => RESTART_BUDGET,
            false => START_BUDGET,
        };
        // The work of the interrupt, for the entries before the timers start and after
        let work = self.refill(timer, 0, budget, Self::REFILL_WORK);
        if self.next == 0 {
            // Nothing to play
            timer.with(|ex| {
                ex.mode = StepMode::Idle;
                ex.notify();
            });
            return;
        }
        self.stats.starts += 1;
        self.running = true;
        self.hw.start();
        // The rest, while the first entries play: what is left of the work (the next interrupts,
        // at the end of the first entries, go on)
        let active = self.active();
        self.refill(timer, active, Self::REFILL_WORK, work);
    }

    /// Renders and writes up to `budget` entries while there is room ahead of `active`, `work`
    /// units of work at most (an entry written, a tick rendered: see [QUOTA]), then the STOP and
    /// its guard. Returns the work left. Before the train starts it writes what the train must
    /// last ([Self::START_AHEAD]), whatever the work.
    /// The timers play on meanwhile (a tick rendered takes up to a tick), so
    /// while the train plays, the entry playing is read again every few units of work ([QUOTA],
    /// see [Self::quota]): the outputs due are written, and the refill stops where the DMA could
    /// reach the entry to write (the train may stop at the STOP, an underrun) or where it could
    /// delay the event of an output (the interrupt returns, and its event comes on time)
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn refill(&mut self, timer: &SoftTimer, mut active: u32, mut budget: u32, mut work: u32) -> u32 {
        let first = self.next;
        let mut idle = false;
        // The clocks written, before the train starts (see `START_AHEAD`)
        let mut ahead = 0u32;
        // The clocks written ahead of the entry playing, when last looked at (all of them before
        // the train starts): the ring short of time below [Self::LONG_ROOM]
        let mut room = 0u32;
        // The units of work left before the timers are looked at again (none to wait for before
        // the train starts: only the runs of quiet ticks are bounded then)
        let mut quota = match self.running {
            true => 0,
            false => u32::MAX,
        };
        loop {
            if quota == 0 {
                active = self.active();
                self.apply_due(timer, Self::due(active, false));
                (quota, room) = self.quota(active);
                if quota == 0 {
                    break;
                }
            }
            // As the entry playing was when looked at: the DMA only moves it on
            let ready = self.running || ahead >= Self::START_AHEAD;
            if (ready && (budget == 0 || work == 0)) || (Self::limit(active).wrapping_sub(self.next) as i32) <= 0 {
                break;
            }
            if self.piece_len > 0 {
                ahead = ahead.saturating_add(self.encode_entry());
                budget = budget.saturating_sub(1);
                quota = quota.saturating_sub(1);
                work = work.saturating_sub(1);
            } else if idle || OUTPUT_SLOTS - (self.fifo_len as usize) < RENDER_OUTPUTS {
                break;
            } else {
                // A tick rendered takes a unit; the quiet ones before it, a fraction of one
                let units = quota.min(work);
                let mut max = units.saturating_sub(1).saturating_mul(QUIET_PER_UNIT).saturating_add(1).min(Self::QUIET_RUN);
                let short = match self.running {
                    true => room,
                    false => ahead,
                } < Self::LONG_ROOM;
                if short {
                    max = max.min(SHORT_TICKS);
                }
                let (ticks, done) = self.render(timer, max);
                idle = done;
                if short && self.piece_len == 0 {
                    self.flush_short();
                }
                let spent = 1 + (ticks + QUIET_PER_UNIT - 2) / QUIET_PER_UNIT;
                quota = quota.saturating_sub(spent);
                work = work.saturating_sub(spent);
            }
        }
        // The STOP after the last entry written (still in place when nothing was)
        if !self.running || self.next != first {
            self.write_stop(self.next);
        }
        work
    }

    /// The last entry whose outputs are due, `active` playing: up to it at its event, up to the
    /// one before otherwise (its event may come after its steps, which the outputs follow)
    #[inline(always)]
    fn due(active: u32, event: bool) -> u32 {
        match event {
            true => active,
            false => active.wrapping_sub(1),
        }
    }

    /// The units of work the refill may do (up to [QUOTA]) before it looks at the timers again,
    /// `active` playing, and the clocks written ahead of it (the room):
    /// - the DMA must not reach [Self::next] before they and the STOP are written: it loads an
    ///   entry at the start of the one before, so the entries from the one after the entry playing
    ///   to the one two before [Self::next] must last [ROOM_TICKS] ticks for the first unit (a tick
    ///   rendered, the entry and the STOP written), and [RENDER_TICKS] more for each other one;
    /// - the entry of the next output to write must start after them (the entries written before
    ///   it, after the one playing): its event would come late otherwise
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn quota(&mut self, active: u32) -> (u32, u32) {
        let room = self.clocks_between(active, self.next.wrapping_sub(1));
        let mut quota = Self::units(room, Self::ROOM);
        if quota == 0 || self.fifo_len == self.unstamped {
            return (quota, room);
        }
        if let Some(&(stamp, _)) = self.fifo.get(self.fifo_head as usize) {
            quota = quota.min(Self::units(self.clocks_between(active, stamp), Self::UNIT));
        }
        (quota, room)
    }

    /// The units of work (up to [QUOTA]) within `clocks`, the first one taking `first` (no
    /// division: a few additions at most)
    #[inline(always)]
    fn units(clocks: u32, first: u32) -> u32 {
        let (mut units, mut need) = (0, first);
        while units < QUOTA && clocks >= need {
            units += 1;
            need += Self::UNIT;
        }
        units
    }

    /// The clocks of the entries written after `active` and before `end`: where the one before
    /// `end` ends, less where `active` does (both written by [Self::encode_entry]: the STOP and its
    /// guard are past `end`, and rewritten before an entry after them plays)
    #[inline]
    fn clocks_between(&mut self, active: u32, end: u32) -> u32 {
        if (end.wrapping_sub(active.wrapping_add(1)) as i32) <= 0 {
            return 0;
        }
        let ends = <H::Encoder as TrainEncoder>::ends(self.hw.ring());
        let at = |index: u32| ends.get(Self::slot(index)).copied().unwrap_or(0);
        at(end.wrapping_sub(1)).wrapping_sub(at(active))
    }

    /// The slot of entry `index` in [TrainEncoder::ends]
    #[inline(always)]
    fn slot(index: u32) -> usize {
        (index & (Self::LEN - 1)) as usize
    }

    /// The STOP at entry `at` and its guard after it: step-less, as long as an entry can be, the
    /// STOP with an event. Written by a copy of the encoder, which leaves the state of the period
    /// being written (a pulse, the levels of the pins) as it is: the STOP ends a pulse that the
    /// last entry raised (the train may stall there, the STEP pin low)
    #[inline]
    fn write_stop(&mut self, at: u32) {
        let mut silent = self.encoder.clone();
        let ring = self.hw.ring();
        let mut stop = quiet(MAX_CLOCKS);
        silent.encode(ring, at, &mut stop, true);
        let mut guard = quiet(MAX_CLOCKS);
        silent.encode(ring, at.wrapping_add(1), &mut guard, false);
    }

    /// Writes the next entry of the oldest piece, with the event of its outputs or of a refill
    /// mark: in the first entry longer than the event's offset, or the last one (as
    /// [TrainEncoder::event_at] predicts). Returns its length
    #[inline]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn encode_entry(&mut self) -> u32 {
        let Some(piece) = self.pieces.get_mut(self.piece_head as usize) else {
            return 0;
        };
        let clocks = self.encoder.entry_clocks(&piece.period);
        let last = clocks >= piece.period.clocks;
        let outputs = match self.front_placed {
            true => 0,
            false => piece.outputs,
        };
        let mark = self.next.wrapping_sub(self.last_event) >= Self::MARK_EVERY;
        let place = (outputs > 0 || mark) && (clocks > Self::OFFSET || last);
        let ring = self.hw.ring();
        let done = self.encoder.encode(ring, self.next, &mut piece.period, place);
        self.t_written = self.t_written.wrapping_add(clocks);
        if let Some(end) = <H::Encoder as TrainEncoder>::ends(ring).get_mut(Self::slot(self.next)) {
            *end = self.t_written;
        }
        if place {
            if outputs > 0 {
                self.stamp(outputs);
                self.front_placed = true;
            }
            self.last_event = self.next;
        }
        self.next = self.next.wrapping_add(1);
        self.stats.entries = self.stats.entries.wrapping_add(1);
        if done {
            self.piece_head = ((self.piece_head as usize + 1) % PIECE_SLOTS) as u8;
            self.piece_len -= 1;
            self.front_placed = false;
        }
        clocks
    }

    /// Renders up to `max` ticks of the executor (one at least): a run of quiet ticks (no steps,
    /// no outputs), and the tick that ends it. Returns the ticks rendered, and whether the executor
    /// is idle (nothing to render: no plan, or a watched one): the train ends
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn render(&mut self, timer: &SoftTimer, max: u32) -> (u32, bool) {
        let (quiet, last, len, pre, at) = timer.with(|ex| {
            let (quiet, last) = ex.render_ticks(max.max(1));
            let deferred = &ex.render_outputs;
            let len = (deferred.len as usize).min(RENDER_OUTPUTS);
            (quiet, last, len, (deferred.pre as usize).min(len), ex.render_at)
        });
        // The time of the ticks rendered (the tests of a slow interrupt)
        #[cfg(test)]
        engine_tests::spend_render(quiet, last.is_some());
        self.quiet_ticks(quiet);
        let Some(stepped) = last else {
            // A run of quiet ticks only
            return (quiet, false);
        };
        let idle = match len {
            0 => self.render_tick(timer, stepped, &[], 0, at),
            _ => {
                // The outputs it deferred (the executor keeps them until its next tick)
                let mut outputs = [NO_OUTPUT; RENDER_OUTPUTS];
                timer.with(|ex| outputs[..len].copy_from_slice(&ex.render_outputs.outputs[..len]));
                self.render_tick(timer, stepped, &outputs[..len], pre, at)
            }
        };
        (quiet + 1, idle)
    }

    /// `n` ticks ([Self::QUIET_RUN] at most) that step nothing and defer no output: as many
    /// [Self::quiet_tick]s without outputs. The open piece is split once at most, as they split
    /// it: its first [MAX_CLOCKS] closed where it passes twice [MAX_CLOCKS] (see
    /// [Self::flush_long]), which the run passes once at most (it lasts [MAX_CLOCKS] at most)
    #[inline]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn quiet_ticks(&mut self, n: u32) {
        if n == 0 {
            return;
        }
        self.open_if_none();
        self.open.period.clocks += n * Self::TICK;
        self.flush_long();
    }

    /// A tick before the first one opens a piece: the lead-in of a train, or the gap after its end
    #[inline(always)]
    fn open_if_none(&mut self) {
        if self.open_state == Open::None {
            self.open_piece();
        }
    }

    /// The piece [Self::open_if_none] opens
    #[inline(never)]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn open_piece(&mut self) {
        self.open = Piece {
            period: quiet(Self::TICK),
            outputs: 0,
        };
        // A new train starts on a tick; the gap of a train playing goes on where it ended
        if !self.running {
            self.phase = 0;
        }
        #[cfg(test)]
        if self.running {
            self.stretches.push((self.t_open, Self::TICK));
        }
        self.open_state = match self.running {
            true => Open::Building,
            false => Open::LeadIn,
        };
    }

    /// A tick of the executor (`stepped`: its steps; `None`, idle) and its outputs, the first
    /// `pre` of them before its steps; `at`, where its motors step in it ([StepPlan::next_timed]).
    /// Returns whether the executor is idle
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn render_tick(&mut self, timer: &SoftTimer, stepped: Option<hwa::CoordSel>, outputs: &[Output], pre: usize, at: [u8; 4]) -> bool {
        let Some(channels) = stepped else {
            self.end(timer, outputs);
            return true;
        };
        self.open_if_none();
        let steps = (channels.bits() as u16) & MOTOR_BITS;
        if steps == 0 {
            self.quiet_tick(timer, outputs);
            return false;
        }
        let (before, after) = outputs.split_at(pre);
        if steps & (steps - 1) == 0 {
            // A motor alone (most ticks)
            let m = (steps.trailing_zeros() as usize).wrapping_sub(2);
            let time = Self::sub_tick(at.get(m).copied().unwrap_or(0));
            if !before.is_empty() {
                self.before_steps(timer, before, time);
            }
            self.place_step(steps, time);
        } else {
            self.place_steps(timer, steps, before, at);
        }
        // The open piece through the tick
        self.open.period.clocks += Self::TICK;
        for output in after {
            self.attach(timer, *output);
        }
        false
    }

    /// The steps of several motors in a tick, in the order they are due (the earliest first)
    #[inline(never)]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn place_steps(&mut self, timer: &SoftTimer, steps: u16, before: &[Output], at: [u8; 4]) {
        let mut left = steps;
        while left != 0 {
            let (mut motor, mut time) = (left, u32::MAX);
            for (m, at) in at.iter().enumerate() {
                let bit = 1u16 << (m + 2);
                if left & bit != 0 {
                    let t = Self::sub_tick(*at);
                    if t < time {
                        (motor, time) = (bit, t);
                    }
                }
            }
            if left == steps && !before.is_empty() {
                self.before_steps(timer, before, time);
            }
            left &= !motor;
            self.place_step(motor, time);
        }
    }

    /// The step of `motor`, `at` clocks into the tick: the open piece (which ends at [Self::phase]
    /// into the tick) closes there and a piece of its own starts. Too close to the steps of the
    /// open piece for the encoder, it steps with them, or later (see the module)
    #[inline]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn place_step(&mut self, motor: u16, at: u32) {
        let end = self.open.period.clocks + at;
        let len = end.saturating_sub(self.phase);
        let min = self.encoder.min_clocks(&self.open.period);
        let mut wait = 0;
        if len < min {
            let period = &self.open.period;
            // With them: not a step of the same motor, nor after a direction or an output written
            // after them
            if 2 * len < min
                && period.steps != 0
                && period.steps & motor == 0
                && period.dir_mask == 0
                && self.open.outputs == 0
            {
                self.open.period.steps |= motor;
                // Off its time unless due with them (the open piece starts at its time)
                self.stats.nudged += (end != self.phase) as u32;
                return;
            }
            wait = min - len;
            self.stats.nudged += 1;
        }
        self.open.period.clocks = len + wait;
        self.close(true);
        self.open = Piece {
            period: Period {
                steps: motor,
                clocks: 0,
                dir_high: 0,
                dir_mask: 0,
            },
            outputs: 0,
        };
        self.open_state = Open::Building;
        self.phase = at + wait;
    }

    /// A tick without steps: its outputs go to a step-less period split there (written by its
    /// event), unless the open piece takes them (a lead-in, or directions in the train)
    #[inline]
    fn quiet_tick(&mut self, timer: &SoftTimer, outputs: &[Output]) {
        if outputs.is_empty() || self.open_state == Open::LeadIn || self.in_train(outputs) {
            for output in outputs {
                self.attach(timer, *output);
            }
            self.open.period.clocks += Self::TICK;
            self.flush_long();
        } else {
            self.close(false);
            self.open = Piece {
                period: quiet(Self::TICK),
                outputs: 0,
            };
            self.open_state = Open::Building;
            for output in outputs {
                self.attach(timer, *output);
            }
        }
    }

    /// The outputs before the steps of a tick (a window starts), the first of them `at` clocks
    /// into it: at the event of a step-less tail of the open piece, `LEAD_CLOCKS` before the
    /// steps, when it is long enough to split
    fn before_steps(&mut self, timer: &SoftTimer, before: &[Output], at: u32) {
        if self.open_state == Open::Building && !self.in_train(before) {
            let tail = Self::OFFSET + Self::LEAD;
            let len = (self.open.period.clocks + at).saturating_sub(self.phase);
            let mut head = self.open.period;
            head.clocks = len.saturating_sub(tail);
            if len > tail && head.clocks >= self.encoder.min_clocks(&head) {
                self.open.period.clocks = head.clocks;
                self.close(false);
                self.open = Piece {
                    period: quiet(tail),
                    outputs: 0,
                };
                self.open_state = Open::Building;
                // The tail ends at the steps
                self.phase = at;
            }
        }
        for output in before {
            self.attach(timer, *output);
        }
    }

    /// The executor is idle: the open piece closes, and the outputs of the idle tick (the motion
    /// stopped: the laser off in `M4`, the delayed tool changes) go to a piece of their own. The
    /// train ends there (its STOP)
    fn end(&mut self, timer: &SoftTimer, outputs: &[Output]) {
        if self.open_state == Open::LeadIn {
            // Nothing stepped: no train
            for output in outputs {
                self.attach(timer, *output);
            }
            self.open_state = Open::None;
            return;
        }
        self.close(false);
        if !outputs.is_empty() {
            self.open = Piece {
                period: quiet(Self::TICK),
                outputs: 0,
            };
            self.open_state = Open::Building;
            for output in outputs {
                self.attach(timer, *output);
            }
            self.close(false);
        }
    }

    /// The open piece takes an output: in its DIR pins (directions in the train), written at once
    /// (a lead-in: before the train starts) or at its event
    fn attach(&mut self, timer: &SoftTimer, output: Output) {
        if Self::TRAIN_DIRS
            && let Output::Direction(forward, mask) = output
        {
            Self::set_directions(&mut self.open.period, forward, mask);
            return;
        }
        if self.open_state == Open::LeadIn {
            timer.with(|ex| ex.apply_output(output));
            return;
        }
        if self.fifo_len as usize == OUTPUT_SLOTS {
            self.stats.early_outputs += 1;
            timer.with(|ex| ex.apply_output(output));
            return;
        }
        let slot = (self.fifo_head as usize + self.fifo_len as usize) % OUTPUT_SLOTS;
        if let Some(entry) = self.fifo.get_mut(slot) {
            *entry = (0, output);
            self.fifo_len += 1;
            self.unstamped += 1;
            self.open.outputs += 1;
        }
    }

    /// Whether every output goes to the DIR pins of the train (no event)
    #[inline]
    fn in_train(&self, outputs: &[Output]) -> bool {
        Self::TRAIN_DIRS && outputs.iter().all(|output| matches!(output, Output::Direction(..)))
    }

    /// The DIR pins of `period` for the forward directions `forward` of the motors of `mask`, as
    /// the step actuator writes them (high forward, but the motors wired the other way round)
    #[inline]
    fn set_directions(period: &mut Period, forward: hwa::CoordSel, mask: hwa::CoordSel) {
        let inverted = <hwa::Contract as hwa::HwiContract>::STEPPER_DIR_INVERTED.intersection(mask);
        let mask = (mask.bits() as u16) & MOTOR_BITS;
        let high = (forward.symmetric_difference(inverted).bits() as u16) & mask;
        period.dir_high = (period.dir_high & !mask) | high;
        period.dir_mask |= mask;
    }

    /// A long open piece (steps far apart) is written as it grows: its head (an entry as long as
    /// they can be), while the rest (more than that) can still be split
    #[inline(always)]
    fn flush_long(&mut self) {
        if self.open.period.clocks > 2 * MAX_CLOCKS {
            self.split_long(MAX_CLOCKS);
        }
    }

    /// The ring short of time, a render that closed nothing: the open piece is written as it
    /// grows in entries of [Self::SHORT] (the rest, more than that, can still be split)
    #[inline(never)]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn flush_short(&mut self) {
        if self.open_state != Open::None && self.open.period.clocks > 2 * Self::SHORT {
            self.split_long(Self::SHORT);
        }
    }

    /// The split of [Self::flush_long] and [Self::flush_short]: the open piece's first `head`
    /// clocks closed, the rest (step-less) open
    #[inline(never)]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn split_long(&mut self, head: u32) {
        let rest = self.open.period.clocks - head;
        self.open.period.clocks = head;
        self.close(false);
        self.open = Piece {
            period: quiet(rest),
            outputs: 0,
        };
        self.open_state = Open::Building;
    }

    /// Closes the open piece, to be written. `step_follows`: the steps of the next piece start
    /// where it ends, which must be `LEAD_CLOCKS` after the last event with outputs (stretched
    /// otherwise). Also stretched to what the encoder needs (a pulse, a direction change)
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn close(&mut self, step_follows: bool) {
        if self.open_state == Open::None {
            return;
        }
        self.open_state = Open::None;
        let mut piece = self.open;
        let period = &mut piece.period;
        let mut stretch = self.encoder.min_clocks(period).saturating_sub(period.clocks);
        period.clocks += stretch;
        if piece.outputs > 0 {
            let mut at = self.encoder.event_at(period);
            // `event_at` grows with the period only while it is short: settled in two rounds
            for _ in 0..3 {
                let need = at + Self::LEAD;
                if !step_follows || period.clocks >= need {
                    break;
                }
                stretch += need - period.clocks;
                period.clocks = need;
                at = self.encoder.event_at(period);
            }
            self.t_event = Some(self.t_open.wrapping_add(at));
        } else if step_follows && let Some(t_event) = self.t_event {
            let elapsed = self.t_open.wrapping_add(period.clocks).wrapping_sub(t_event);
            if elapsed < Self::LEAD {
                stretch += Self::LEAD - elapsed;
                period.clocks += Self::LEAD - elapsed;
            }
        }
        if stretch > 0 {
            self.stats.stretched += 1;
            self.stats.stretched_clocks = self.stats.stretched_clocks.saturating_add(stretch);
        }
        self.t_open = self.t_open.wrapping_add(period.clocks);
        #[cfg(test)]
        if stretch > 0 {
            self.stretches.push((self.t_open, stretch));
        }
        if let Some(t_event) = self.t_event
            && self.t_open.wrapping_sub(t_event) >= Self::LEAD
        {
            self.t_event = None;
        }
        let slot = (self.piece_head as usize + self.piece_len as usize) % PIECE_SLOTS;
        if let Some(entry) = self.pieces.get_mut(slot) {
            *entry = piece;
            self.piece_len += 1;
        }
    }

    /// Stamps the oldest `n` unstamped outputs with the entry being written
    #[inline]
    fn stamp(&mut self, n: u8) {
        let first = self.fifo_len - self.unstamped;
        for k in 0..n {
            let slot = (self.fifo_head as usize + (first + k) as usize) % OUTPUT_SLOTS;
            if let Some(entry) = self.fifo.get_mut(slot) {
                entry.0 = self.next;
            }
        }
        self.unstamped -= n;
    }

    /// Writes the outputs whose entry is `active` or before it, in one critical section
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    fn apply_due(&mut self, timer: &SoftTimer, active: u32) {
        let stamped = self.fifo_len - self.unstamped;
        let mut due = 0u8;
        while due < stamped {
            let slot = (self.fifo_head as usize + due as usize) % OUTPUT_SLOTS;
            if self.fifo.get(slot).is_none_or(|(stamp, _)| (active.wrapping_sub(*stamp) as i32) < 0) {
                break;
            }
            due += 1;
        }
        if due == 0 {
            return;
        }
        let (fifo, head) = (&self.fifo, self.fifo_head as usize);
        timer.with(|ex| {
            for k in 0..due as usize {
                if let Some((_, output)) = fifo.get((head + k) % OUTPUT_SLOTS) {
                    ex.apply_output(*output);
                }
            }
        });
        self.fifo_head = ((head + due as usize) % OUTPUT_SLOTS) as u8;
        self.fifo_len -= due;
    }
}

cfg_if::cfg_if! {
    if #[cfg(step_train)] {
        use super::motion_step_plan_executor::STEP_DRIVER;

        /// The board's step engine
        type EngineHw = <hwa::Contract as hwa::HwiContract>::StepEngine;

        const _: () = assert!(
            <hwa::Contract as hwa::HwiContract>::TICKER_STOPS_WHEN_IDLE,
            "step-engine-dma: the step ticker only runs the watched plans (TICKER_STOPS_WHEN_IDLE)"
        );
        const _: () = assert!(
            hwa::CoordSel::all_axis().bits() as u16 & !MOTOR_BITS == 0,
            "step-engine-dma: the step engine drives the motors of E, X, Y and Z only"
        );
        #[cfg(multi_extruder)]
        compile_error!("step-engine-dma: one extruder only (the step engine drives one E motor)");
        #[cfg(not(feature = "mks_robin_nano_v3_1"))]
        compile_error!("step-engine-dma: only the SKR Mini E3 V3 (its step streams) and the MKS Robin Nano V3.1 have a step engine so far");

        /// The renderer of [STEP_DRIVER], reached by the engine's interrupt only
        struct EngineCell(core::cell::UnsafeCell<StepEngine<EngineHw>>);

        // SAFETY: only the engine's interrupt reaches it (`step_engine_irq`), which does not preempt
        // itself
        unsafe impl Sync for EngineCell {}

        static STEP_ENGINE: EngineCell = EngineCell(core::cell::UnsafeCell::new(StepEngine::new()));

        /// Pends the engine's interrupt (see [StepEngineHw::pend])
        #[inline(always)]
        pub(crate) fn pend() {
            <EngineHw as StepEngineHw>::pend();
        }

        /// The interrupt of the step engine (its compare interrupt, at the highest priority, or
        /// pended): the board's handler calls it once its flag is cleared
        #[unsafe(no_mangle)]
        #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
        pub extern "Rust" fn step_engine_irq(event: bool) {
            // SAFETY: see `EngineCell`
            let engine = unsafe { &mut *STEP_ENGINE.0.get() };
            engine.irq(&STEP_DRIVER, event);
        }

        /// What the renderer counted so far (`M800`)
        pub fn engine_stats() -> EngineStats {
            // SAFETY: the critical section excludes the engine's interrupt, the only writer
            critical_section::with(|_| unsafe { (*STEP_ENGINE.0.get()).stats })
        }

        /// Counts from zero again (`M800 S0`)
        #[cfg(feature = "motion-metrics")]
        pub fn reset_engine_stats() {
            // SAFETY: the critical section excludes the engine's interrupt, the only writer
            critical_section::with(|_| unsafe { (*STEP_ENGINE.0.get()).stats = EngineStats::default() })
        }
    }
}

#[cfg(test)]
pub(crate) mod engine_tests;
