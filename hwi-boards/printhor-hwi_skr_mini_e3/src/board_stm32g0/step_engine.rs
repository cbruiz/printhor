//! The step streams of the SKR Mini E3 V3 (`step-engine-dma`, `srk_timer_engine_opt.md`): each
//! motor plays its steps from a ring of absolute times, one per edge, loaded into its timer
//! channel at each match (see [hwa::step_streams]).
//!
//! The DMA of the STM32G0 can not write its GPIO ports (they sit on the core's IOPORT bus), so the
//! STEP pins are outputs of two timers that **run free, in lockstep**:
//!
//! | Motor | STEP pin | Output | Its stream |
//! |---|---|---|---|
//! | X | PB13 | TIM1_CH1N (AF2) | `DMA2_CH1`, request 20 (TIM1_CH1), 16 bits |
//! | Y | PB10 | TIM2_CH3 (AF2) | `DMA2_CH2`, request 28 (TIM2_CH3), 32 bits |
//! | E | PB3 | TIM2_CH2 (AF2) | `DMA2_CH3`, request 27 (TIM2_CH2), 32 bits |
//! | Z | PB0 | TIM1_CH2N (AF2) | its compare interrupt (`TIM1_CC`), level 0 |
//!
//! - **The time** is TIM2's counter (32 bits), a count every 2⁻⁶ of a tick (390.625 ns at 40 kHz:
//!   `PSC` 24). TIM1 (16 bits) counts the same: its `TRGO` on enable starts TIM2 (trigger mode on
//!   `ITR0`) with the same prescaler, so its counter is TIM2's modulo 2¹⁶ (it wraps every 25.6 ms,
//!   far beyond what the engine writes ahead).
//! - **Each STEP channel toggles its pin** when the counter reaches its compare (preload off), and
//!   that match makes its stream load the next time of its ring: a circular DMA channel on the
//!   channel's own request, or, for Z (no fourth DMA channel: serial port 2, the SD card, the EEPROM
//!   and the TMC UART take the others), its compare interrupt, which moves a time already past two
//!   counts ahead. Pulsed drivers: two times per step, the rise and the fall.
//! - **The engine's interrupt** is TIM2's compare 4 (`TIM2`), level 1: Z's interrupt (level 0)
//!   preempts it.
//! - **Parked** (a motor without steps), a channel's output is forced to its level and its stream
//!   is off.
//!
//! The DIR pins (PB12, PB2, PC5, PB4) can not be outputs of these timers: the engine's interrupt
//! writes them at their time, as the enables and the tools.
//!
//! What moves (the board's checks below): the BLTouch servo (PA1, TIM2_CH2 without the engine)
//! goes to TIM15_CH1N; serial port 1 (`DMA2_CH2`/`CH3`) is not available with the engine. The
//! laser of PA8 is on LPTIM2 with or without it (PA8's TIM1_CH1 is X's timer, see `io::laser`).
use core::sync::atomic::{AtomicU32, Ordering};
use embassy_stm32::interrupt::InterruptExt;
use embassy_stm32::pac;
use hwa::step_engine::StepPulseMode;
use hwa::step_streams::{COUNTS_PER_TICK, MOTORS, Ring, StreamHw, Width};
use printhor_hwa_common as hwa;

#[cfg(feature = "with-serial-port-1")]
compile_error!("SKR Mini E3 V3, step-engine-dma: serial port 1 takes DMA2_CH2 and DMA2_CH3, the step streams of Y and E");
#[cfg(all(feature = "with-probe", feature = "with-coolant"))]
compile_error!("SKR Mini E3 V3, step-engine-dma: the probe's servo moves to TIM15 (PA1, TIM15_CH1N), the coolant's timer");

/// The step mode (`STEP_PULSE_MODE`): `edge` (one edge per step: the TMC2209 with `dedge`, which
/// `with-trinamic` sets) or `pulsed` (a pulse per step: every driver)
#[cfg(feature = "with-trinamic")]
#[const_env::env_item("STEP_PULSE_MODE")]
const STEP_PULSE_MODE: &str = "edge";
/// The step mode (`STEP_PULSE_MODE`): `pulsed` (a pulse per step), or `edge` (one edge per step,
/// only for drivers that step on both edges: `dedge`)
#[cfg(not(feature = "with-trinamic"))]
#[const_env::env_item("STEP_PULSE_MODE")]
const STEP_PULSE_MODE: &str = "pulsed";

/// What the engine keeps up with, all the motors together (`MAX_STEP_RATE`, steps/s; `0`: no cap),
/// edge mode. The cap measured for the step engine before the streams (the P3Steel, 2026-12-09:
/// 80 % of its ceiling, 71 % of the CPU at it). The streams cost a fraction of it per step and
/// nothing per tick, but are not measured yet: the cap stays until they are
/// (`srk_timer_engine_opt.md`, Phase 4)
#[cfg(feature = "with-trinamic")]
#[const_env::env_item("MAX_STEP_RATE")]
pub(super) const MAX_STEP_RATE: u32 = 28_000;
/// What the engine keeps up with, all the motors together (`MAX_STEP_RATE`, steps/s; `0`: no cap),
/// pulsed. The cap measured for the step engine before the streams (the P3Steel, 2026-12-09), kept
/// until the streams are measured (`srk_timer_engine_opt.md`, Phase 4)
#[cfg(not(feature = "with-trinamic"))]
#[const_env::env_item("MAX_STEP_RATE")]
pub(super) const MAX_STEP_RATE: u32 = 24_000;

/// The width of a step pulse, `pulsed` mode (`STEP_PULSE_WIDTH_NS`, nanoseconds): the high time,
/// and as much low time after it at least. 2 µs covers every common driver (A4988 1 µs, DRV8825
/// 1.9 µs, TMC2209 100 ns)
#[const_env::env_item("STEP_PULSE_WIDTH_NS")]
const STEP_PULSE_WIDTH_NS: u32 = 2_000;

/// The entries of each motor's ring (`STEP_ENGINE_RING_ENTRIES`, a power of two): two bytes each
/// for X and Z, four for Y and E (64: 768 bytes). The steps of a motor at its fastest (a step per
/// tick) between two interrupts of the engine, with room to spare: 64 at least pulsed (two entries
/// per step), 32 in edge mode
#[const_env::env_item("STEP_ENGINE_RING_ENTRIES")]
const STEP_ENGINE_RING_ENTRIES: usize = 64;

const LEN: usize = STEP_ENGINE_RING_ENTRIES;
const MASK: u32 = LEN as u32 - 1;

/// The clock of TIM1 and TIM2: TIMPCLK, the system clock (AHB and APB undivided)
const TIMER_HZ: u32 = <super::Contract as hwa::HwiContract>::PROCESSOR_SYS_CK_MHZ;

const fn pulse_mode(name: &str) -> StepPulseMode {
    match name.as_bytes() {
        b"edge" => StepPulseMode::Edge,
        b"pulsed" => StepPulseMode::Pulsed,
        _ => panic!("STEP_PULSE_MODE: `edge` or `pulsed`"),
    }
}

const MODE: StepPulseMode = pulse_mode(STEP_PULSE_MODE);

#[cfg(not(feature = "with-trinamic"))]
const _: () = assert!(
    !matches!(MODE, StepPulseMode::Edge),
    "STEP_PULSE_MODE=edge needs drivers that step on both edges (the TMC2209's dedge, set by with-trinamic)"
);

const TICK_HZ: u32 = <super::Contract as hwa::HwiContract>::STEP_PLANNER_CLOCK_FREQUENCY;
const TICK_CLOCKS: u32 = TIMER_HZ / TICK_HZ;
const _: () = assert!(
    TIMER_HZ % TICK_HZ == 0 && TICK_CLOCKS % COUNTS_PER_TICK == 0,
    "STEP_PLANNER_CLOCK_FREQUENCY (step-engine-dma): 1 MHz divided by a whole number (40000, 50000, 62500, 100000, 125000...): \
     the 64 MHz timers count 2⁻⁶ of a tick, a whole number of their clocks"
);

/// The prescaler of both timers: a count every 2⁻⁶ of a tick
const PSC: u32 = TICK_CLOCKS / COUNTS_PER_TICK - 1;
const _: () = assert!(PSC <= u16::MAX as u32, "STEP_PLANNER_CLOCK_FREQUENCY: too slow for the prescaler");

/// A pulse (pulsed: the high time, and the low time after it at least), counts
const PULSE_COUNTS: u32 = (STEP_PULSE_WIDTH_NS as u64 * TIMER_HZ as u64).div_ceil(1_000_000_000 * (PSC as u64 + 1)) as u32;

/// The shortest time between two edges of a motor on a DMA stream, counts: its next time in the
/// compare well within it (the DMA's latency, behind the other channels: a few clocks each)
const DMA_GAP: u32 = 4;

/// The shortest time between two edges of Z, counts (12.5 µs at 40 kHz): its interrupt loads the
/// next time within it, unless a critical section holds it off (it moves a time already past)
const Z_GAP: u32 = 32;

/// The motors, as the engine indexes them
const E: usize = 0;
const X: usize = 1;
const Y: usize = 2;
const Z: usize = 3;

/// The motors of the board's axes
const HAS: [bool; MOTORS] = [
    cfg!(feature = "with-e-axis"),
    cfg!(feature = "with-x-axis"),
    cfg!(feature = "with-y-axis"),
    cfg!(feature = "with-z-axis"),
];

/// The STEP pins on GPIOB of the motors: E PB3, X PB13, Y PB10, Z PB0
const STEP_PINS: [usize; MOTORS] = [3, 13, 10, 0];

/// The DMA channels of the streams (of DMA2: `CH1` X, `CH2` Y, `CH3` E), their DMAMUX channels and
/// the requests of their timer channels (RM0444 Table 59)
const DMA_X: usize = 0;
const DMA_Y: usize = 1;
const DMA_E: usize = 2;
const STREAMS: [(usize, usize, u8); 3] = [(DMA_X, 7, 20), (DMA_Y, 8, 28), (DMA_E, 9, 27)];

/// The rings the streams play: written by the engine's interrupt only (zeros: in `.bss`)
struct Rings {
    e: [u32; LEN],
    x: [u16; LEN],
    y: [u32; LEN],
    z: [u16; LEN],
}

struct RingsCell(core::cell::UnsafeCell<Rings>);

// SAFETY: only the engine's interrupt writes them (see `StreamHw`); the DMA and Z's interrupt read
unsafe impl Sync for RingsCell {}

static RINGS: RingsCell = RingsCell(core::cell::UnsafeCell::new(Rings {
    e: [0; LEN],
    x: [0; LEN],
    y: [0; LEN],
    z: [0; LEN],
}));

/// The slot of Z's ring its interrupt loads next (wrapping: the engine takes it modulo the ring)
static Z_NEXT: AtomicU32 = AtomicU32::new(0);

/// The output compare mode that forces a STEP channel to `high`
const fn forced(high: bool) -> pac::timer::vals::OcmGp {
    match high {
        true => pac::timer::vals::OcmGp::FORCE_ACTIVE,
        false => pac::timer::vals::OcmGp::FORCE_INACTIVE,
    }
}

/// The compare mode of motor `m`'s channel
#[inline(always)]
fn set_mode(m: usize, mode: pac::timer::vals::OcmGp) {
    match m {
        E => pac::TIM2.ccmr_output(0).modify(|w| w.set_ocm(1, mode)),
        X => pac::TIM1.ccmr_output(0).modify(|w| w.set_ocm(0, mode)),
        Y => pac::TIM2.ccmr_output(1).modify(|w| w.set_ocm(0, mode)),
        _ => pac::TIM1.ccmr_output(0).modify(|w| w.set_ocm(1, mode)),
    }
}

/// Motor `m`'s stream on or off: the DMA request of its channel, Z's compare interrupt
#[inline(always)]
fn set_stream(m: usize, on: bool) {
    match m {
        E => pac::TIM2.dier().modify(|w| w.set_ccde(1, on)),
        X => pac::TIM1.dier().modify(|w| w.set_ccde(0, on)),
        Y => pac::TIM2.dier().modify(|w| w.set_ccde(2, on)),
        _ => pac::TIM1.dier().modify(|w| w.set_ccie(1, on)),
    }
}

/// Clears the compare flag of motor `m`'s channel (`CCxIF`: written 0, the others written 1)
#[inline(always)]
fn clear_flag(m: usize) {
    match m {
        E => pac::TIM2.sr().write_value(pac::timer::regs::SrGp16(!(1 << 2))),
        X => pac::TIM1.sr().write_value(pac::timer::regs::SrAdv(!(1 << 1))),
        Y => pac::TIM2.sr().write_value(pac::timer::regs::SrGp16(!(1 << 3))),
        _ => pac::TIM1.sr().write_value(pac::timer::regs::SrAdv(!(1 << 2))),
    }
}

/// The STEP pins of the board's axes, as a mask of GPIOB
const fn step_pin_mask() -> u32 {
    let mut mask = 0;
    let mut m = 0;
    while m < MOTORS {
        if HAS[m] {
            mask |= 1 << STEP_PINS[m];
        }
        m += 1;
    }
    mask
}

/// The STEP pins of GPIOB to `mode`
#[inline]
fn set_pin_modes(mode: pac::gpio::vals::Moder) {
    pac::GPIOB.moder().modify(|w| {
        for m in 0..MOTORS {
            if HAS[m] {
                w.set_moder(STEP_PINS[m], mode);
            }
        }
    });
}

/// Sets the timers, the DMA streams, the pins and the interrupts up, and starts the timers, once
/// at boot (the peripherals taken: nobody else uses them). The STEP pins stay GPIO outputs (the
/// step ticker's) until a train starts; every channel parked, low
pub fn init(
    _tim1: embassy_stm32::Peri<'static, embassy_stm32::peripherals::TIM1>,
    _tim2: embassy_stm32::Peri<'static, embassy_stm32::peripherals::TIM2>,
    _dma_x: embassy_stm32::Peri<'static, embassy_stm32::peripherals::DMA2_CH1>,
    _dma_y: embassy_stm32::Peri<'static, embassy_stm32::peripherals::DMA2_CH2>,
    _dma_e: embassy_stm32::Peri<'static, embassy_stm32::peripherals::DMA2_CH3>,
) {
    use pac::timer::vals;
    embassy_stm32::rcc::enable_and_reset::<embassy_stm32::peripherals::TIM1>();
    embassy_stm32::rcc::enable_and_reset::<embassy_stm32::peripherals::TIM2>();
    let (t1, t2) = (pac::TIM1, pac::TIM2);

    // Both: a count every 2⁻⁶ of a tick, the whole range, no preload of the compares
    t1.psc().write_value(PSC as u16);
    t2.psc().write_value(PSC as u16);
    t1.arr().write_value(pac::timer::regs::ArrCore(0xFFFF));
    t2.arr().write_value(u32::MAX);
    // X (CH1) and Z (CH2) parked low; CH3 and CH4 unused
    t1.ccmr_output(0).write(|w| {
        w.set_ocm(0, forced(false));
        w.set_ocm(1, forced(false));
    });
    // E (CH2) parked low; Y (CH3) parked low, the engine's event (CH4) frozen: a compare flag
    t2.ccmr_output(0).write(|w| w.set_ocm(1, forced(false)));
    t2.ccmr_output(1).write(|w| {
        w.set_ocm(0, forced(false));
        w.set_ocm(1, vals::OcmGp::FROZEN);
    });
    // CH1N, CH2N alone: OCxN = OCxREF (CCxNP 0)
    t1.ccer().write(|w| {
        w.set_ccne(0, HAS[X]);
        w.set_ccne(1, HAS[Z]);
    });
    t1.bdtr().write(|w| w.set_moe(true));
    t2.ccer().write(|w| {
        w.set_cce(1, HAS[E]);
        w.set_cce(2, HAS[Y]);
    });
    // The prescalers loaded, the counters at 0, the flags clear
    t1.egr().write(|w| w.set_ug(true));
    t2.egr().write(|w| w.set_ug(true));
    t1.sr().write_value(pac::timer::regs::SrAdv(0));
    t2.sr().write_value(pac::timer::regs::SrGp16(0));

    // The streams: circular, from the rings into the compares, armed for good (their requests off)
    // SAFETY: the rings are not written yet; their addresses only
    let rings = unsafe { &*RINGS.0.get() };
    let compares = [
        (DMA_X, t1.ccr(0).as_ptr() as u32, rings.x.as_ptr() as u32, pac::bdma::vals::Size::BITS16),
        (DMA_Y, t2.ccr(2).as_ptr() as u32, rings.y.as_ptr() as u32, pac::bdma::vals::Size::BITS32),
        (DMA_E, t2.ccr(1).as_ptr() as u32, rings.e.as_ptr() as u32, pac::bdma::vals::Size::BITS32),
    ];
    for ((channel, dmamux, request), (_, compare, ring, size)) in STREAMS.iter().zip(compares) {
        pac::DMAMUX1.ccr(*dmamux).write(|w| w.set_dmareq_id(*request));
        let ch = pac::DMA2.ch(*channel);
        ch.cr().write(|_| {});
        ch.par().write_value(compare);
        ch.mar().write_value(ring);
        ch.ndtr().write(|w| w.set_ndt(LEN as u16));
        ch.cr().write(|w| {
            w.set_dir(pac::bdma::vals::Dir::FROM_MEMORY);
            w.set_circ(true);
            w.set_minc(true);
            w.set_psize(size);
            w.set_msize(size);
            w.set_pl(pac::bdma::vals::Pl::VERY_HIGH);
            w.set_en(true);
        });
    }

    // The STEP pins: AF2 (still GPIO outputs)
    for m in 0..MOTORS {
        let pin = STEP_PINS[m];
        if HAS[m] {
            pac::GPIOB.afr(pin / 8).modify(|w| w.set_afr(pin % 8, 2));
        }
    }

    // Lockstep: TIM1's enable (its TRGO) starts TIM2
    t1.cr2().write(|w| w.set_mms(vals::Mms::ENABLE));
    t2.smcr().write(|w| {
        w.set_ts(vals::Ts::ITR0);
        w.set_sms(vals::Sms::TRIGGER_MODE);
    });
    t1.cr1().write(|w| w.set_cen(true));

    // Z's stream, level 0 (alone with the step ticker, which only runs while the engine is
    // stopped); the engine's interrupt below it
    embassy_stm32::interrupt::TIM1_CC.set_priority(super::irq_priority::STEP_ENGINE);
    embassy_stm32::interrupt::TIM2.set_priority(super::irq_priority::STEP_STREAMS);
    // SAFETY: their handlers are below
    unsafe {
        embassy_stm32::interrupt::TIM1_CC.enable();
        embassy_stm32::interrupt::TIM2.enable();
    }
}

/// The step streams of the board ([StreamHw]): TIM1, TIM2, their DMA streams and Z's interrupt
pub struct SkrStreams;

impl StreamHw for SkrStreams {
    const NEW: Self = Self;
    const MODE: StepPulseMode = MODE;
    const LEN: usize = LEN;
    const WIDTH: [Width; MOTORS] = [Width::Word, Width::Half, Width::Word, Width::Half];
    const PULSE: [u32; MOTORS] = [PULSE_COUNTS, PULSE_COUNTS, PULSE_COUNTS, if PULSE_COUNTS > Z_GAP { PULSE_COUNTS } else { Z_GAP }];
    const MIN_GAP: [u32; MOTORS] = {
        let dma = match MODE {
            StepPulseMode::Pulsed if PULSE_COUNTS > DMA_GAP => PULSE_COUNTS,
            _ => DMA_GAP,
        };
        let z = if dma > Z_GAP { dma } else { Z_GAP };
        [dma, dma, dma, z]
    };
    /// 100 µs at 40 kHz: the latency of the engine's interrupt (the critical sections of the tasks,
    /// up to ~12 µs measured; Z's interrupt) and the setup time of the DIR pins it writes
    const LEAD: u32 = 4 * COUNTS_PER_TICK;

    #[inline(always)]
    fn now(&self) -> u32 {
        pac::TIM2.cnt().read()
    }

    #[inline(always)]
    fn ring(&mut self, motor: usize) -> Ring<'_> {
        // SAFETY: only the engine's interrupt holds the handle (see `StreamHw`)
        let rings = unsafe { &mut *RINGS.0.get() };
        match motor {
            E => Ring::Word(&mut rings.e),
            X => Ring::Half(&mut rings.x),
            Y => Ring::Word(&mut rings.y),
            _ => Ring::Half(&mut rings.z),
        }
    }

    #[inline(always)]
    fn read_index(&self, motor: usize) -> u32 {
        let left = match motor {
            E => pac::DMA2.ch(DMA_E).ndtr().read().ndt(),
            X => pac::DMA2.ch(DMA_X).ndtr().read().ndt(),
            Y => pac::DMA2.ch(DMA_Y).ndtr().read().ndt(),
            _ => return Z_NEXT.load(Ordering::Relaxed) & MASK,
        };
        (LEN as u32).wrapping_sub(left as u32) & MASK
    }

    #[inline(always)]
    fn compare(&self, motor: usize) -> u32 {
        match motor {
            E => pac::TIM2.ccr(1).read(),
            X => pac::TIM1.ccr(0).read().0 & 0xFFFF,
            Y => pac::TIM2.ccr(2).read(),
            _ => pac::TIM1.ccr(1).read().0 & 0xFFFF,
        }
    }

    #[inline(always)]
    fn set_compare(&mut self, motor: usize, t: u32) {
        match motor {
            E => pac::TIM2.ccr(1).write_value(t),
            X => pac::TIM1.ccr(0).write_value(pac::timer::regs::Ccr1ch(t & 0xFFFF)),
            Y => pac::TIM2.ccr(2).write_value(t),
            _ => pac::TIM1.ccr(1).write_value(pac::timer::regs::Ccr1ch(t & 0xFFFF)),
        }
    }

    fn park(&mut self, motor: usize, high: bool) {
        set_stream(motor, false);
        set_mode(motor, forced(high));
    }

    fn unpark(&mut self, motor: usize) {
        // A stale flag would load (or interrupt) at once
        clear_flag(motor);
        set_mode(motor, pac::timer::vals::OcmGp::TOGGLE);
        set_stream(motor, true);
    }

    fn set_event(&mut self, t: Option<u32>) {
        let t2 = pac::TIM2;
        match t {
            Some(t) => {
                t2.ccr(3).write_value(t);
                t2.sr().write_value(pac::timer::regs::SrGp16(!(1 << 4)));
                t2.dier().modify(|w| w.set_ccie(3, true));
                // Not ahead of the counter: no match until it wraps
                if (t.wrapping_sub(t2.cnt().read()) as i32) <= 0 {
                    embassy_stm32::interrupt::TIM2.pend();
                }
            }
            None => t2.dier().modify(|w| w.set_ccie(3, false)),
        }
    }

    #[inline(always)]
    fn pend() {
        embassy_stm32::interrupt::TIM2.pend();
    }

    /// The pins keep the levels the timers left on them (edge mode: the next step is the other
    /// edge)
    fn steps_to_gpio(&mut self) {
        let gpiob = pac::GPIOB;
        let mask = step_pin_mask();
        let high = gpiob.idr().read().0 & mask;
        gpiob.bsrr().write_value(pac::gpio::regs::Bsrr(high | ((mask & !high) << 16)));
        set_pin_modes(pac::gpio::vals::Moder::OUTPUT);
    }

    /// Every channel forced to the level of its pin first, so that the timers take them where they
    /// are (from `IDR`: the pins may be timer outputs already, `ODR` is not theirs)
    fn steps_to_timer(&mut self) -> u8 {
        let levels = pac::GPIOB.idr().read().0;
        let mut high = 0;
        for m in 0..MOTORS {
            let level = HAS[m] && levels & (1 << STEP_PINS[m]) != 0;
            set_stream(m, false);
            set_mode(m, forced(level));
            high |= (level as u8) << m;
        }
        set_pin_modes(pac::gpio::vals::Moder::ALTERNATE);
        high
    }
}

unsafe extern "Rust" {
    fn step_streams_irq();
}

/// The engine's interrupt: TIM2's compare 4 (its flag set), or pended
#[unsafe(no_mangle)]
#[allow(non_snake_case)]
#[cfg_attr(feature = "motion-in-ram", unsafe(link_section = ".data.ram_func"))]
unsafe extern "C" fn TIM2() {
    pac::TIM2.sr().write_value(pac::timer::regs::SrGp16(!(1 << 4)));
    // SAFETY: the firmware's handler, called from this interrupt only
    unsafe { step_streams_irq() }
}

/// Z's stream: its compare matched (its pin toggled). The next time of its ring into the compare;
/// a time not ahead of the counter (held off by a critical section), two counts ahead
#[unsafe(no_mangle)]
#[allow(non_snake_case)]
#[cfg_attr(feature = "motion-in-ram", unsafe(link_section = ".data.ram_func"))]
unsafe extern "C" fn TIM1_CC() {
    let t1 = pac::TIM1;
    if !t1.sr().read().ccif(1) {
        return;
    }
    t1.sr().write_value(pac::timer::regs::SrAdv(!(1 << 2)));
    if !t1.dier().read().ccie(1) {
        return;
    }
    let next = Z_NEXT.load(Ordering::Relaxed);
    // SAFETY: a read of a slot the engine wrote before (the engine writes the slots ahead of it)
    let t = unsafe { core::ptr::addr_of!((*RINGS.0.get()).z).cast::<u16>().add((next & MASK) as usize).read_volatile() };
    Z_NEXT.store(next.wrapping_add(1), Ordering::Relaxed);
    let now = t1.cnt().read().cnt();
    let t = match t.wrapping_sub(now) as i16 {
        ahead if ahead < 2 => now.wrapping_add(2),
        _ => t,
    };
    t1.ccr(1).write_value(pac::timer::regs::Ccr1ch(t as u32));
}
