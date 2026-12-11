//! The step engine: a hardware DDA (`isr_plan.md`, Phase 3).
//!
//! A timer fed by a circular DMA plays the step pulses, instead of an interrupt per tick:
//! - The DDA of the step executor still runs tick by tick, ahead of time. The renderer (the
//!   firmware's) turns its ticks into **periods** ([Period]): the motors that step at the start of
//!   the period and its length, up to the next tick that steps.
//! - An **encoder** ([TrainEncoder]) writes each period as one or more **entries** of a ring: the
//!   words the DMA streams write, per period, into the timer and, where the DMA reaches them, into
//!   the GPIO ports.
//! - The timer plays the ring. At each update a DMA burst loads the length (`ARR`) and the compares
//!   (`CCR1`..`CCR4`) of the period after the next one: the preload registers make the ring run
//!   one entry ahead of the output, deterministically.
//!
//! The encoder ([BsrrEncoder]): the STEP and DIR pins stay GPIO outputs, and one DMA stream per
//! port writes its `BSRR` at a compare of the timer (`CCRx` constant). The MKS Robin Nano V3.1. The
//! MCUs whose DMA can not write the GPIO ports (the STM32G0 of the SKR Mini E3 V3: its GPIO sits on
//! the core's IOPORT bus) play their steps as timer outputs instead, one stream of step times per
//! motor: see [crate::step_streams]. The trait ([TrainEncoder]) still leaves the DIR pins to the CPU
//! when an encoder does not write them ([TrainEncoder::DIRECTIONS_IN_TRAIN]).
//!
//! In both step modes ([StepPulseMode]): **pulsed** (any driver) and **edge** (one edge per step: the
//! TMC2209 with `dedge`).
//!
//! The compare interrupt of one channel ([Ccr::Event]) is the engine's interrupt: the entries that
//! carry an event (a tool, a direction the encoder does not write, the enables) or a refill mark
//! fire it. The decoders ([TrainEncoder::decode]) play a ring as the hardware would: the host replica
//! of the tests and of the native simulator.

use core::marker::PhantomData;

/// How a motor is told to step on its STEP pin
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum StepPulseMode {
    /// A pulse per step (high, then low): every driver. The timer outputs run in PWM mode 1; with
    /// `BSRR`, a step takes two entries (set, then reset)
    Pulsed,
    /// One edge per step, rising or falling: the drivers whose STEP input steps on both edges (the
    /// TMC2209 with `dedge`, which `with-trinamic` sets). The timer outputs toggle; with `BSRR`, a
    /// step takes one entry
    Edge,
}

/// The motors an engine drives: E, X, Y and Z, the bits 2 to 5 of a `CoordSel`
pub const MOTOR_BITS: u16 = 0b11_1100;

/// The `CoordSel` bit of the motors (the layouts and the tests of the engine)
pub mod motor {
    /// E (bit 2 of a `CoordSel`)
    pub const E: u16 = 1 << 2;
    /// X (bit 3)
    pub const X: u16 = 1 << 3;
    /// Y (bit 4)
    pub const Y: u16 = 1 << 4;
    /// Z (bit 5)
    pub const Z: u16 = 1 << 5;
}

/// The motors of `bits` (a `CoordSel`) as an index of the tables of 16 entries of the layouts:
/// bit 0 E, bit 1 X, bit 2 Y, bit 3 Z
#[inline(always)]
pub const fn nibble(bits: u16) -> usize {
    ((bits & MOTOR_BITS) >> 2) as usize
}

/// The table of one port for a layout ([BsrrLayout::STEP_PINS], [BsrrLayout::DIR_PINS]): for
/// each nibble of motors ([nibble]), the mask of their pins on this port. `pins` holds the pin of
/// E, X, Y and Z on this port, `-1` when elsewhere
pub const fn nibble_table(pins: [i8; 4]) -> [u16; 16] {
    let mut table = [0u16; 16];
    let mut n = 0;
    while n < 16 {
        let mut mask = 0u16;
        let mut k = 0;
        while k < 4 {
            if n & (1 << k) != 0 && pins[k] >= 0 {
                mask |= 1 << pins[k];
            }
            k += 1;
        }
        table[n] = mask;
        n += 1;
    }
    table
}

/// The entries of the ring the CPU loads in the timer when it starts: the one that plays at once
/// and the one in the preload registers. The DMA burst of the timer starts with the third
pub const PRIMED: usize = 2;

/// The longest entry: a period of the 16-bit timers (`ARR` up to `0xFFFE`, so that [NEVER] is
/// never reached)
pub const MAX_CLOCKS: u32 = 0xFFFF;

/// A compare that never matches (see [MAX_CLOCKS]). Its flag rises all the same, at the end of the
/// entry: the timers raise the flag of a compare above `ARR` at the counter overflow (`CCxIF`,
/// RM0090 and RM0444). An entry without an event ends with the engine's interrupt (spurious: the
/// engine finds nothing to do, see the firmware's `serve`)
pub const NEVER: u16 = 0xFFFF;

/// The words of the burst of the timer that sets the periods, per entry: `ARR`, `RCR`, `CCR1`,
/// `CCR2`, `CCR3`, `CCR4` (consecutive registers from `ARR` on every advanced timer: `TIMx_DCR`
/// with `DBA` at `ARR` and `DBL` 5)
pub const MASTER_WORDS: usize = 6;

/// The role of a compare channel (`CCR1`..`CCR4`) of the timer that sets the periods
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Ccr {
    /// The compare interrupt of the engine (its events, its refill marks)
    Event,
    /// A constant compare: the DMA request of a port stream ([BsrrEncoder])
    Const(u16),
    /// Unused (zero)
    Unused,
}

/// A period of the step train, as the renderer builds it
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct Period {
    /// The motors that step at its start (`CoordSel` bits)
    pub steps: u16,
    /// Its length in timer clocks (what is left to write while it is being encoded)
    pub clocks: u32,
    /// The DIR pins written in the period ([TrainEncoder::DIRECTIONS_IN_TRAIN]): the motors of
    /// `dir_mask` whose DIR pin goes high
    pub dir_high: u16,
    /// The motors whose DIR pin the period writes (none: zero). After the step of its start, by
    /// [TrainEncoder::DIR_HOLD_CLOCKS] at least
    pub dir_mask: u16,
}

/// An entry of the ring as the hardware plays it ([TrainEncoder::decode])
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct EntryView {
    /// Its length (timer clocks)
    pub clocks: u32,
    /// The motors that step in it
    pub steps: u16,
    /// When they step (clocks from its start)
    pub step_at: u32,
    /// The motors whose DIR pin changes in it, and their new level (high: set)
    pub dir_mask: u16,
    pub dir_high: u16,
    /// When the DIR pins change (clocks from its start)
    pub dir_at: u32,
    /// When its compare interrupt fires (clocks from its start), if it does
    pub event_at: Option<u32>,
    /// The motors whose STEP pin it leaves high (pulsed: a pulse that the next entry ends)
    pub held: u16,
}

/// The length of the next entry of a period of `rest` clocks: at most [MAX_CLOCKS], never leaving
/// less than `min` for the next one
#[inline(always)]
pub const fn chunk(rest: u32, min: u32) -> u32 {
    if rest <= MAX_CLOCKS {
        rest
    } else if rest - MAX_CLOCKS >= min {
        MAX_CLOCKS
    } else {
        rest - min
    }
}

/// The slot of entry `index` in a ring of `len` entries played by a burst of the timer: the DMA
/// starts with the third entry ([PRIMED]) at the first slot
#[inline(always)]
pub const fn burst_slot(index: u32, len: usize) -> usize {
    (index as usize + len - PRIMED) % len
}

/// The slot of entry `index` in a ring of `len` entries written to a port at a compare of the
/// entry's own period (no preload): the DMA starts with the first entry
#[inline(always)]
pub const fn port_slot(index: u32, len: usize) -> usize {
    index as usize % len
}

/// Turns the periods of the step train into the entries of the ring a board's DMA plays
/// A copy of an encoder (its state as it is) writes what ends a train: the STOP and its guard
pub trait TrainEncoder: Sized + Clone {
    /// The encoder at boot (a constant: the engine is a static)
    const NEW: Self;
    /// The ring: one array per DMA stream, [Self::LEN] entries
    type Ring;
    /// The ring at boot (zeros)
    const RING: Self::Ring;
    /// The entries of the ring (a power of two)
    const LEN: usize;
    /// The step mode
    const MODE: StepPulseMode;
    /// Whether the DIR pins are written by the train ([BsrrEncoder]) instead of by the CPU at
    /// the events
    const DIRECTIONS_IN_TRAIN: bool;
    /// The timer clocks of a tick of the DDA
    const TICK_CLOCKS: u32;
    /// When the compare interrupt fires in an entry that carries an event (clocks from its start,
    /// or before its end if shorter): after the step pulse of its start
    const EVENT_OFFSET: u32;
    /// The shortest entry (the DMA bursts must end within it)
    const MIN_CLOCKS: u32;
    /// The hold time of a DIR pin after a step edge ([Self::DIRECTIONS_IN_TRAIN])
    const DIR_HOLD_CLOCKS: u32;
    /// The setup time of a DIR pin before a step edge ([Self::DIRECTIONS_IN_TRAIN])
    const DIR_SETUP_CLOCKS: u32;
    /// What the CPU needs after an event fires to have its outputs written: the latency of the
    /// engine's interrupt (the critical sections of the tasks delay it) and the setup time of the
    /// DIR pins it writes. The renderer places the events of the outputs due before a step so much
    /// before it
    const LEAD_CLOCKS: u32;
    /// The length of the next entry of `period`
    fn entry_clocks(&self, period: &Period) -> u32;
    /// The shortest length `period` can be written with (its pulse, its DIR pins: see
    /// [Self::DIR_HOLD_CLOCKS]), before it is written
    fn min_clocks(&self, period: &Period) -> u32;
    /// When the event of `period` fires (clocks from its start) if it carries one, before it is
    /// written (whatever the period being written meanwhile): in its first entry longer than
    /// [Self::EVENT_OFFSET] (after the step pulse), or its last one
    fn event_at(&self, period: &Period) -> u32;
    /// Writes the next entry of `period` (taking it from `period`) as entry `index` of `ring`.
    /// `event`: its compare interrupt fires. Returns whether the whole period is written
    fn encode(&mut self, ring: &mut Self::Ring, index: u32, period: &mut Period, event: bool) -> bool;
    /// Where each entry of `ring` ends, as the renderer wrote it (its running clock, wrapping), by
    /// slot ([Self::LEN] of them): the time the entries ahead of the one playing last, without
    /// reading the ring back. Not played
    fn ends(ring: &mut Self::Ring) -> &mut [u32];
    /// The state of the pins a decoder keeps (the levels of the ports)
    type Replay: Default;
    /// Entry `index` of `ring`, as the hardware plays it (the host replica)
    fn decode(replay: &mut Self::Replay, ring: &Self::Ring, index: u32) -> EntryView;
}

/// The burst of the master timer of an entry. The compares one by one (no loop): the roles are
/// the layout's constants, resolved at build time (a jump per compare and entry otherwise)
#[inline(always)]
fn master_words(words: &mut [u16; MASTER_WORDS], ccrs: &[Ccr; 4], clocks: u32, event: bool, offset: u32) {
    words[0] = (clocks - 1) as u16;
    words[1] = 0;
    words[2] = ccr_word(ccrs[0], clocks, event, offset);
    words[3] = ccr_word(ccrs[1], clocks, event, offset);
    words[4] = ccr_word(ccrs[2], clocks, event, offset);
    words[5] = ccr_word(ccrs[3], clocks, event, offset);
}

/// The value of a compare of the master timer in an entry (see [master_words])
#[inline(always)]
fn ccr_word(ccr: Ccr, clocks: u32, event: bool, offset: u32) -> u16 {
    match ccr {
        Ccr::Event => match event {
            true => offset.min(clocks - 1) as u16,
            false => NEVER,
        },
        Ccr::Const(value) => value,
        Ccr::Unused => 0,
    }
}

/// The length and the event of an entry of the master timer's burst
fn decode_master(words: &[u16; MASTER_WORDS], ccrs: &[Ccr; 4]) -> (u32, Option<u32>) {
    let clocks = words[0] as u32 + 1;
    let event = ccrs
        .iter()
        .zip(words[2..].iter())
        .find(|(ccr, _)| **ccr == Ccr::Event)
        .and_then(|(_, at)| ((*at as u32) < clocks).then_some(*at as u32));
    (clocks, event)
}

//#region "The BSRR encoder"

/// The ports and the timer of the [BsrrEncoder]: a timer whose burst sets the periods (and the
/// compares that trigger the streams of the ports), and one DMA stream per port writing its
/// `BSRR` at a constant compare of each period
pub trait BsrrLayout {
    /// The step mode
    const MODE: StepPulseMode;
    /// The timer clocks of a tick of the DDA
    const TICK_CLOCKS: u32;
    /// The width of a step pulse (pulsed), timer clocks
    const PULSE_CLOCKS: u32;
    /// See [TrainEncoder::EVENT_OFFSET]
    const EVENT_OFFSET: u32;
    /// See [TrainEncoder::MIN_CLOCKS]
    const MIN_CLOCKS: u32;
    /// See [TrainEncoder::DIR_HOLD_CLOCKS]
    const DIR_HOLD_CLOCKS: u32;
    /// See [TrainEncoder::DIR_SETUP_CLOCKS]
    const DIR_SETUP_CLOCKS: u32;
    /// See [TrainEncoder::LEAD_CLOCKS]
    const LEAD_CLOCKS: u32;
    /// The roles of `CCR1`..`CCR4` of the timer: the event, and the constant compares that
    /// trigger the streams of the ports
    const MASTER: [Ccr; 4];
    /// The compare (index in [Self::MASTER]) that triggers the stream of each port
    const PORT_CCR: &'static [usize];
    /// Per port: the STEP pins of each nibble of motors ([nibble_table])
    const STEP_PINS: &'static [[u16; 16]];
    /// Per port: the DIR pins of each nibble of motors ([nibble_table])
    const DIR_PINS: &'static [[u16; 16]];
}

/// The ring of a [BsrrEncoder]: the burst of the timer and the `BSRR` words of each port
pub struct BsrrRing<const LEN: usize, const P: usize> {
    /// The timer's burst ([MASTER_WORDS] half-words)
    pub master: [[u16; MASTER_WORDS]; LEN],
    /// The `BSRR` words of each port: pins set in the low half, reset in the high one
    pub ports: [[u32; LEN]; P],
    /// Where each entry ends (see [TrainEncoder::ends])
    pub ends: [u32; LEN],
}

/// The encoder of the STEP and DIR pins written by DMA to the `BSRR` of their ports
/// ([BsrrLayout]): `LEN` entries, `P` ports. A period with steps takes:
/// - pulsed: an entry of the pulse width (the STEP pins set), then the rest (reset, with the DIR
///   pins that change);
/// - edge: one entry (the STEP pins toggled: the encoder keeps their levels); with a direction
///   change, an entry of the hold time, then the rest (the DIR pins).
pub struct BsrrEncoder<L: BsrrLayout, const LEN: usize, const P: usize> {
    /// The level of the STEP pins of each port (edge)
    levels: [u16; P],
    /// The STEP pins the head of the period set (pulsed): the next entry resets them
    raised: [u16; P],
    /// Where the period being written is: its head (0), the entry after the pulse or the hold (1),
    /// the rest (2)
    phase: u8,
    _layout: PhantomData<L>,
}

impl<L: BsrrLayout, const LEN: usize, const P: usize> BsrrEncoder<L, LEN, P> {
    /// The length of the first entry of `period` (whatever the period being written): the pulse,
    /// the hold of the DIR pins after the edge, or a chunk
    #[inline(always)]
    fn head_clocks(period: &Period) -> u32 {
        match (period.steps != 0, L::MODE) {
            (true, StepPulseMode::Pulsed) => L::PULSE_CLOCKS,
            (true, StepPulseMode::Edge) if period.dir_mask != 0 => L::DIR_HOLD_CLOCKS,
            _ => chunk(period.clocks, L::MIN_CLOCKS),
        }
    }

    const CHECKS: () = {
        assert!(LEN.is_power_of_two() && LEN >= 8, "the ring: a power of two, 8 entries at least");
        assert!(L::STEP_PINS.len() == P && L::DIR_PINS.len() == P && L::PORT_CCR.len() == P, "one table per port");
        assert!(L::TICK_CLOCKS >= L::MIN_CLOCKS, "a tick of the DDA is the shortest period");
        assert!(L::EVENT_OFFSET < L::TICK_CLOCKS, "the event of an entry fires within a tick");
        assert!(
            !matches!(L::MODE, StepPulseMode::Pulsed) || L::PULSE_CLOCKS + L::MIN_CLOCKS <= L::TICK_CLOCKS,
            "a step pulse and its low time fit in a tick"
        );
        assert!(L::PULSE_CLOCKS >= L::MIN_CLOCKS && L::DIR_HOLD_CLOCKS >= L::MIN_CLOCKS, "entries of MIN_CLOCKS at least");
    };

    pub const fn new() -> Self {
        #[allow(clippy::let_unit_value)]
        let _ = Self::CHECKS;
        Self {
            levels: [0; P],
            raised: [0; P],
            phase: 0,
            _layout: PhantomData,
        }
    }

    /// The level of the STEP pins (edge mode) from the output registers of the ports (`ODR`, in
    /// the order of the layout): when the engine starts, after the CPU stepped them (the tick)
    pub fn sync_levels(&mut self, odr: [u16; P]) {
        for (k, level) in self.levels.iter_mut().enumerate() {
            *level = odr[k] & L::STEP_PINS[k][15];
        }
        self.raised = [0; P];
        self.phase = 0;
    }
}

impl<L: BsrrLayout, const LEN: usize, const P: usize> Clone for BsrrEncoder<L, LEN, P> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<L: BsrrLayout, const LEN: usize, const P: usize> Copy for BsrrEncoder<L, LEN, P> {}

impl<L: BsrrLayout, const LEN: usize, const P: usize> Default for BsrrEncoder<L, LEN, P> {
    fn default() -> Self {
        Self::new()
    }
}

/// The levels of the pins of the ports, as a decoder plays a [BsrrRing]
pub struct BsrrReplay<const P: usize> {
    pub odr: [u16; P],
}

impl<const P: usize> Default for BsrrReplay<P> {
    fn default() -> Self {
        Self { odr: [0; P] }
    }
}

impl<L: BsrrLayout, const LEN: usize, const P: usize> TrainEncoder for BsrrEncoder<L, LEN, P> {
    const NEW: Self = Self::new();
    type Ring = BsrrRing<LEN, P>;
    const RING: Self::Ring = BsrrRing {
        master: [[0; MASTER_WORDS]; LEN],
        ports: [[0; LEN]; P],
        ends: [0; LEN],
    };
    const LEN: usize = LEN;
    const MODE: StepPulseMode = L::MODE;
    const DIRECTIONS_IN_TRAIN: bool = true;
    const TICK_CLOCKS: u32 = L::TICK_CLOCKS;
    const EVENT_OFFSET: u32 = L::EVENT_OFFSET;
    const MIN_CLOCKS: u32 = L::MIN_CLOCKS;
    const DIR_HOLD_CLOCKS: u32 = L::DIR_HOLD_CLOCKS;
    const DIR_SETUP_CLOCKS: u32 = L::DIR_SETUP_CLOCKS;
    const LEAD_CLOCKS: u32 = L::LEAD_CLOCKS;

    #[inline(always)]
    fn entry_clocks(&self, period: &Period) -> u32 {
        match self.phase {
            0 => Self::head_clocks(period),
            _ => chunk(period.clocks, L::MIN_CLOCKS),
        }
    }

    /// The head (the pulse, or the hold of the DIR pins after the edge) and the entry that writes
    /// the DIR pins, which stay so long before the next step
    #[inline]
    fn min_clocks(&self, period: &Period) -> u32 {
        let rest = match period.dir_mask != 0 {
            true => L::MIN_CLOCKS.max(L::DIR_SETUP_CLOCKS),
            false => L::MIN_CLOCKS,
        };
        match (period.steps != 0, L::MODE, period.dir_mask != 0) {
            (true, StepPulseMode::Pulsed, _) => L::PULSE_CLOCKS + rest,
            (true, StepPulseMode::Edge, true) => L::DIR_HOLD_CLOCKS + rest,
            _ => rest,
        }
    }

    /// The head of a pulse (or of a hold) is not longer than the offset: the entry after it
    #[inline]
    fn event_at(&self, period: &Period) -> u32 {
        let head = Self::head_clocks(period).max(1);
        if head > L::EVENT_OFFSET || head >= period.clocks {
            L::EVENT_OFFSET.min(head - 1)
        } else {
            head + L::EVENT_OFFSET.min(chunk(period.clocks - head, L::MIN_CLOCKS).max(1) - 1)
        }
    }

    #[inline]
    fn encode(&mut self, ring: &mut Self::Ring, index: u32, period: &mut Period, event: bool) -> bool {
        let clocks = self.entry_clocks(period);
        let mut words = [0u32; P];
        if self.phase == 0 && period.steps != 0 {
            // The head: the step edges
            let n = nibble(period.steps);
            for (k, word) in words.iter_mut().enumerate() {
                let pins = L::STEP_PINS[k][n];
                *word = match L::MODE {
                    StepPulseMode::Pulsed => {
                        self.raised[k] = pins;
                        pins as u32
                    }
                    StepPulseMode::Edge => {
                        let level = self.levels[k];
                        self.levels[k] = level ^ pins;
                        ((pins & !level) as u32) | (((pins & level) as u32) << 16)
                    }
                };
            }
            period.steps = 0;
            self.phase = match (L::MODE, period.dir_mask != 0) {
                (StepPulseMode::Edge, false) => 2,
                _ => 1,
            };
        } else if self.phase < 2 {
            // After the pulse or the hold (or a period without steps): the pulse ends, the DIR
            // pins change
            let up = nibble(period.dir_mask & period.dir_high);
            let down = nibble(period.dir_mask & !period.dir_high);
            for (k, word) in words.iter_mut().enumerate() {
                let reset = self.raised[k] | L::DIR_PINS[k][down];
                *word = (L::DIR_PINS[k][up] as u32) | ((reset as u32) << 16);
                self.raised[k] = 0;
            }
            period.dir_mask = 0;
            self.phase = 2;
        }
        if let Some(master) = ring.master.get_mut(burst_slot(index, LEN)) {
            master_words(master, &L::MASTER, clocks, event, L::EVENT_OFFSET);
        }
        let slot = port_slot(index, LEN);
        for (port, word) in ring.ports.iter_mut().zip(words.iter()) {
            if let Some(entry) = port.get_mut(slot) {
                *entry = *word;
            }
        }
        period.clocks -= clocks;
        let done = period.clocks == 0;
        if done {
            self.phase = 0;
        }
        done
    }

    #[inline(always)]
    fn ends(ring: &mut Self::Ring) -> &mut [u32] {
        &mut ring.ends
    }

    type Replay = BsrrReplay<P>;

    fn decode(replay: &mut BsrrReplay<P>, ring: &Self::Ring, index: u32) -> EntryView {
        let (clocks, event_at) = decode_master(&ring.master[burst_slot(index, LEN)], &L::MASTER);
        let slot = port_slot(index, LEN);
        let mut view = EntryView {
            clocks,
            event_at,
            ..EntryView::default()
        };
        for (k, odr) in replay.odr.iter_mut().enumerate() {
            let word = ring.ports[k][slot];
            let (set, reset) = (word as u16, (word >> 16) as u16);
            // BSRR: a pin both set and reset is set
            let level = (*odr & !reset) | set;
            let changed = *odr ^ level;
            *odr = level;
            let at = match L::MASTER[L::PORT_CCR[k]] {
                Ccr::Const(at) => at as u32,
                _ => 0,
            };
            for m in 0..4 {
                let bit = 1u16 << (m + 2);
                let step = L::STEP_PINS[k][1 << m];
                let edge = match L::MODE {
                    StepPulseMode::Pulsed => changed & level & step,
                    StepPulseMode::Edge => changed & step,
                };
                if edge != 0 {
                    view.steps |= bit;
                    view.step_at = at;
                }
                if matches!(L::MODE, StepPulseMode::Pulsed) && level & step != 0 {
                    view.held |= bit;
                }
                let dir = L::DIR_PINS[k][1 << m];
                if changed & dir != 0 {
                    view.dir_mask |= bit;
                    view.dir_at = at;
                }
                if level & dir != 0 {
                    view.dir_high |= bit;
                }
            }
        }
        view.dir_high &= view.dir_mask;
        view
    }
}

//#endregion

/// The hardware of a step engine, as a board provides it (`HwiContract::StepEngine`): a ZST on
/// the boards, whose methods inline to a few register accesses. Only the engine's interrupt holds
/// it (the firmware's `step_engine_irq`), except [Self::pend]
pub trait StepEngineHw: Sized {
    /// The handle at boot (a constant: the engine is a static)
    const NEW: Self;
    /// The encoder of the board's ring
    type Encoder: TrainEncoder;
    /// The ring the DMA plays. Only the engine's interrupt writes it
    fn ring(&mut self) -> &mut <Self::Encoder as TrainEncoder>::Ring;
    /// Starts playing the ring from its entry 0: the CPU loads entries 0 and 1 in the timers
    /// ([PRIMED]), the DMA plays the rest
    fn start(&mut self);
    /// Stops the timers and the DMA at once: once the writes of the entry playing are done (the
    /// STOP's: it may stop at its start, see [NEVER])
    fn stop(&mut self);
    /// The entry playing, modulo [TrainEncoder::LEN]. Right at the start of a period (while its
    /// DMA requests are served) it may still read as the previous one
    fn active_index(&self) -> u32;
    /// Pends the engine's interrupt: plans queued, or the step ticker handing the plans over. From
    /// any context (the tasks, the step ticker), in a critical section or not
    fn pend();
    /// The STEP pins back to GPIO outputs (the tick runs the homing), keeping their levels. Only
    /// with the engine stopped. Nothing to do where they are GPIO outputs ([BsrrEncoder])
    fn steps_to_gpio(&mut self) {}
    /// The STEP pins to the timer outputs again, keeping their levels
    fn steps_to_timer(&mut self) {}
    /// The encoder state from the pins, before a start (edge: the levels of the STEP pins)
    fn sync(&mut self, _encoder: &mut Self::Encoder) {}
}

#[cfg(all(test, feature = "std"))]
mod tests;
