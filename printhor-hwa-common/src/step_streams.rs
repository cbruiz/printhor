//! The step streams: one stream of step times per motor (`srk_timer_engine_opt.md`).
//!
//! A board whose STEP pins are outputs of timers that **run free** plays each motor's steps from a
//! ring of **absolute times**, one per edge:
//! - Each STEP channel toggles its pin when the counter reaches its compare (`CCRx`), and that same
//!   match makes a DMA stream (or the channel's compare interrupt, a stream in software) load the
//!   next time of the ring into the compare. A motor's steps cost one word each, and nothing per
//!   tick: no shared period, no merge of the motors.
//! - The time unit is the **count**: 2⁻⁶ of a tick of the DDA ([COUNTS_PER_TICK]). A tick is 64
//!   counts, and a step lands within a count of where the DDA's phase crossed it.
//! - The firmware's producer (`motion_step_streams`) runs each motor's DDA up to its next step, and
//!   writes the times ahead of the hardware. One compare of a timer ([StreamHw::set_event]) is the
//!   engine's interrupt: the outputs (the drivers, the tools) at their times, and the refills.
//!
//! **The guard.** After the last time written, a ring always holds a *guard*: a time half the
//! range of the timer ahead ([StreamHw::GUARD]). When a motor runs out of steps the hardware loads
//! it and waits there, instead of loading a stale slot (a phantom step). The producer **parks** the
//! channel before the guard is due (its pin forced to its level, its stream off), and **unparks**
//! it with its next step written straight into the compare.

use crate::step_engine::StepPulseMode;

/// The motors a stream engine drives: E, X, Y and Z, the bits 2 to 5 of a `CoordSel` (index
/// `bit − 2`: E 0, X 1, Y 2, Z 3)
pub const MOTORS: usize = 4;

/// The bits of a count in a tick: the time unit is 2⁻⁶ of a tick
pub const COUNT_BITS: u32 = 6;

/// The counts of a tick of the DDA
pub const COUNTS_PER_TICK: u32 = 1 << COUNT_BITS;

/// The width of a motor's compare, as its ring holds its times
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Width {
    /// A 16-bit timer: the low half of the time
    Half,
    /// A 32-bit timer: the whole time
    Word,
}

/// The ring of a motor, as the producer writes it
pub enum Ring<'a> {
    /// A 16-bit timer's: the low half of each time
    Half(&'a mut [u16]),
    /// A 32-bit timer's
    Word(&'a mut [u32]),
}

/// A slot of a ring: a time, or its low half
pub trait Slot: Copy {
    /// The slot of time `t`
    fn of(t: u32) -> Self;
    /// The time it holds (its low half for a [u16])
    fn time(self) -> u32;
}

impl Slot for u16 {
    #[inline(always)]
    fn of(t: u32) -> Self {
        t as u16
    }
    #[inline(always)]
    fn time(self) -> u32 {
        self as u32
    }
}

impl Slot for u32 {
    #[inline(always)]
    fn of(t: u32) -> Self {
        t
    }
    #[inline(always)]
    fn time(self) -> u32 {
        self
    }
}

/// The guard after the last time of a stream of `width`: a time that far ahead never matches
/// before the producer parks the motor. A little under half the range of the timer, so that a
/// signed difference of times (16 bits) still sees it ahead
pub const fn guard(width: Width) -> u32 {
    match width {
        Width::Half => 0x7F00,
        Width::Word => 0x7FFF_0000,
    }
}

/// The hardware of a stream engine, as a board provides it (`HwiContract::StepStreams`): a ZST on
/// the boards, whose methods inline to a few register accesses. Only the engine's interrupt holds
/// it (the firmware's `step_streams_irq`), except [Self::pend]. Motors by index ([MOTORS])
pub trait StreamHw: Sized {
    /// The handle at boot (a constant: the engine is a static)
    const NEW: Self;
    /// The step mode: [StepPulseMode::Edge], one time per step; [StepPulseMode::Pulsed], two (the
    /// rise and the fall)
    const MODE: StepPulseMode;
    /// The entries of each ring (a power of two)
    const LEN: usize;
    /// The width of each motor's compare
    const WIDTH: [Width; MOTORS];
    /// The guard of each motor ([guard] of its width)
    const GUARD: [u32; MOTORS] = [
        guard(Self::WIDTH[0]),
        guard(Self::WIDTH[1]),
        guard(Self::WIDTH[2]),
        guard(Self::WIDTH[3]),
    ];
    /// The width of a step pulse of each motor (pulsed), counts: what its stream loads the fall
    /// within (a stream in software takes its interrupt's latency)
    const PULSE: [u32; MOTORS];
    /// The shortest time between two edges of a motor, counts: what its stream loads the next
    /// time within (the DMA, or the latency of the interrupt of a stream in software). Pulsed: the
    /// low time after a pulse
    const MIN_GAP: [u32; MOTORS];
    /// What the CPU needs between an event and the step after it, counts: the latency of the
    /// engine's interrupt (the critical sections of the tasks delay it) and the setup time of the
    /// DIR pins it writes
    const LEAD: u32;
    /// The time now (the counter of the engine, counts)
    fn now(&self) -> u32;
    /// The ring of `motor`. Only the engine's interrupt writes it; the hardware reads it
    fn ring(&mut self, motor: usize) -> Ring<'_>;
    /// The slot of `motor`'s ring the hardware loads next, modulo [Self::LEN]
    fn read_index(&self, motor: usize) -> u32;
    /// The compare of `motor` (its low half for a 16-bit timer)
    fn compare(&self, motor: usize) -> u32;
    /// Writes the compare of `motor` (the next time, straight): `t` must be ahead of now
    fn set_compare(&mut self, motor: usize, t: u32);
    /// Parks `motor`: its pin forced to `high` (low when pulsed), its stream off. The compare no
    /// longer toggles the pin nor loads the ring
    fn park(&mut self, motor: usize, high: bool);
    /// Unparks `motor`: its compare toggles the pin and loads the ring again, from the level it was
    /// parked at. Its compare (the next time) and its ring (from [Self::read_index]) are written
    fn unpark(&mut self, motor: usize);
    /// Arms the engine's interrupt at time `t` (`None`: disarmed). A time already past is pended
    fn set_event(&mut self, t: Option<u32>);
    /// Pends the engine's interrupt: plans queued, or the step ticker handing them back. From any
    /// context (the tasks, the step ticker), in a critical section or not
    fn pend();
    /// The STEP pins back to GPIO outputs (the step ticker runs the homing), keeping their levels.
    /// Every motor parked
    fn steps_to_gpio(&mut self) {}
    /// The STEP pins to the timer outputs again, every motor parked at the level of its pin.
    /// Returns those levels (bit `m` for motor `m`)
    fn steps_to_timer(&mut self) -> u8 {
        0
    }
}
