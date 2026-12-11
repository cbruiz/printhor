//! The step engine of the MKS Robin Nano V3.1 (`step-engine-dma`, `isr_plan.md` Phase 3): a
//! timer plays the step pulses from a ring of entries that circular DMA streams write into it and
//! into the GPIO ports, instead of an interrupt per tick (see [hwa::step_engine]).
//!
//! The STEP pins of the board are no timer outputs (PE3, PE0, PB5, PD6), but the DMA2 of the
//! STM32F407 reaches the GPIO ports (AHB1): the STEP and DIR pins stay GPIO outputs, written
//! through the `BSRR` of their ports ([BsrrEncoder]):
//!
//! | Motor | STEP | DIR |
//! |---|---|---|
//! | X | PE3 | PE2 |
//! | Y | PE0 | PB9 |
//! | Z | PB5 | PB4 |
//! | E | PD6 | PD3 |
//!
//! - **TIM8 sets the periods.** At each update (`DMA2` stream 1, channel 7) a burst of 6
//!   half-words loads `ARR`, `RCR`, `CCR1` (the event: its compare interrupt, `TIM8_CC`, is the
//!   engine's interrupt) and `CCR2`..`CCR4`, constant: the compares that trigger the ports.
//! - **One stream per port** writes its `BSRR` at a compare of each period: GPIOE at `CC2`
//!   (stream 3), GPIOB at `CC3` (stream 4), GPIOD at `CC4` (stream 7), all on channel 7. Not
//!   preloaded: the word of an entry is written within it.
//! - The burst at the start of an entry loads the next one, as [hwa::step_engine::PRIMED]
//!   describes: the CPU loads the first two entries when it starts.
//!
//! No DMA interrupt: the engine's interrupt (the event compare, or pended) reads the entry playing
//! from the remaining transfers of the burst's stream (6 half-words per entry).
//!
//! What moves (the board's checks below): SPI1 takes streams 0 and 5 instead of 2 and 3; serial
//! port 1 (USART1: streams 5 and 7) is not available with the engine. A logic analyzer on the
//! STEP and DIR pins (the drivers' headers) sees what the hardware plays.
use embassy_stm32::interrupt::InterruptExt;
use embassy_stm32::pac;
use hwa::step_engine::{BsrrEncoder, BsrrLayout, BsrrRing, Ccr, MASTER_WORDS, StepEngineHw, StepPulseMode, burst_slot, nibble_table};
use printhor_hwa_common as hwa;

#[cfg(feature = "with-serial-port-1")]
compile_error!("MKS Robin Nano V3.1, step-engine-dma: serial port 1 (USART1) takes DMA2 streams 5 and 7, the step engine needs stream 7 (and SPI1 stream 5)");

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

/// The width of a step pulse, `pulsed` mode (`STEP_PULSE_WIDTH_NS`, nanoseconds): the high time,
/// and as much low time after it at least. 2 µs covers every common driver (A4988 1 µs, DRV8825
/// 1.9 µs, TMC2209 100 ns)
#[const_env::env_item("STEP_PULSE_WIDTH_NS")]
const STEP_PULSE_WIDTH_NS: u32 = 2_000;

/// The setup and hold times of a DIR pin around a step edge (`STEP_DIR_HOLD_NS`, nanoseconds):
/// 1 µs covers every common driver (TMC2209 20 ns, A4988 200 ns, DRV8825 650 ns)
#[const_env::env_item("STEP_DIR_HOLD_NS")]
const STEP_DIR_HOLD_NS: u32 = 1_000;

/// The entries of the ring (`STEP_ENGINE_RING_ENTRIES`, a power of two): 24 bytes each. 256
/// entries are 0.64 ms of a pulse on every tick at 200 kHz (two entries per step, pulsed); the
/// engine's interrupt renders them (from the queued plans) every few entries
#[const_env::env_item("STEP_ENGINE_RING_ENTRIES")]
const STEP_ENGINE_RING_ENTRIES: usize = 256;

/// The clock of TIM8: twice PCLK2 (APB2 divided by 2), the system clock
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
const _: () = assert!(
    TIMER_HZ % TICK_HZ == 0,
    "STEP_PLANNER_CLOCK_FREQUENCY (step-engine-dma): 168 MHz divided by a whole number (40000, 50000, 80000, 100000, 200000...): \
     a tick is a whole number of clocks of the timer"
);

/// Timer clocks of `ns` nanoseconds, rounded up
const fn clocks_of(ns: u32) -> u32 {
    (ns as u64 * TIMER_HZ as u64).div_ceil(1_000_000_000) as u32
}

/// A pin of an axis of the build, `-1` without the axis
const fn pin(axis: bool, pin: i8) -> i8 {
    if axis { pin } else { -1 }
}

const X: bool = cfg!(feature = "with-x-axis");
const Y: bool = cfg!(feature = "with-y-axis");
const Z: bool = cfg!(feature = "with-z-axis");
const E: bool = cfg!(feature = "with-e-axis");

/// When the ports are written in each entry (timer clocks from its start): after the burst of the
/// update (6 transfers), so that a step edge does not wait for it
const PORT_AT: u16 = 84;

/// The writes of the ports in an entry done (timer clocks from its start): their compares, and
/// the transfers of their streams
const PORT_WRITTEN: u16 = PORT_AT + 32;

/// The ports of the MKS Robin Nano V3.1 ([BsrrLayout]), in the order of their streams: GPIOE,
/// GPIOB, GPIOD. The pins of each table in the order E, X, Y, Z
pub struct MksLayout;

impl BsrrLayout for MksLayout {
    const MODE: StepPulseMode = MODE;
    const TICK_CLOCKS: u32 = TIMER_HZ / TICK_HZ;
    const PULSE_CLOCKS: u32 = {
        let clocks = clocks_of(STEP_PULSE_WIDTH_NS);
        if clocks > Self::MIN_CLOCKS { clocks } else { Self::MIN_CLOCKS }
    };
    /// After the ports are written (1 µs)
    const EVENT_OFFSET: u32 = 168;
    /// 1 µs: the burst and the port writes end well within it
    const MIN_CLOCKS: u32 = 168;
    const DIR_HOLD_CLOCKS: u32 = {
        let clocks = clocks_of(STEP_DIR_HOLD_NS);
        if clocks > Self::MIN_CLOCKS { clocks } else { Self::MIN_CLOCKS }
    };
    const DIR_SETUP_CLOCKS: u32 = clocks_of(STEP_DIR_HOLD_NS);
    /// 25 µs: the latency of the engine's interrupt (the critical sections of the tasks) to write
    /// the tools and the enables
    const LEAD_CLOCKS: u32 = TIMER_HZ / 40_000;
    const MASTER: [Ccr; 4] = [Ccr::Event, Ccr::Const(PORT_AT), Ccr::Const(PORT_AT), Ccr::Const(PORT_AT)];
    const PORT_CCR: &'static [usize] = &[1, 2, 3];
    const STEP_PINS: &'static [[u16; 16]] = &[
        nibble_table([-1, pin(X, 3), pin(Y, 0), -1]),
        nibble_table([-1, -1, -1, pin(Z, 5)]),
        nibble_table([pin(E, 6), -1, -1, -1]),
    ];
    const DIR_PINS: &'static [[u16; 16]] = &[
        nibble_table([-1, pin(X, 2), -1, -1]),
        nibble_table([-1, -1, pin(Y, 9), pin(Z, 4)]),
        nibble_table([pin(E, 3), -1, -1, -1]),
    ];
}

/// The ports of the ring, in the order of [MksLayout]
const PORTS: usize = 3;

/// The encoder of the ring
pub type MksEncoder = BsrrEncoder<MksLayout, STEP_ENGINE_RING_ENTRIES, PORTS>;

type Ring = BsrrRing<STEP_ENGINE_RING_ENTRIES, PORTS>;

/// The ring the DMA plays: written by the engine's interrupt only (zeros: in `.bss`, the main
/// SRAM: the DMA does not reach the CCM)
struct RingCell(core::cell::UnsafeCell<Ring>);

// SAFETY: only the engine's interrupt writes it (see `StepEngineHw`); the DMA reads it
unsafe impl Sync for RingCell {}

static RING: RingCell = RingCell(core::cell::UnsafeCell::new(<MksEncoder as hwa::step_engine::TrainEncoder>::RING));

/// The DMA2 stream of TIM8's burst (its update) and of each port (GPIOE at `CC2`, GPIOB at `CC3`,
/// GPIOD at `CC4`): channel 7 for all (RM0090 Table 43)
const DMA_BURST: usize = 1;
const DMA_PORTS: [usize; PORTS] = [3, 4, 7];
const DMA_CHANNEL: u8 = 7;

/// The `BSRR` of each port, in the order of [MksLayout]
fn port_bsrr() -> [u32; PORTS] {
    [pac::GPIOE.bsrr().as_ptr() as u32, pac::GPIOB.bsrr().as_ptr() as u32, pac::GPIOD.bsrr().as_ptr() as u32]
}

/// The burst of TIM8 from `ARR` (offset 0x2C: 11) on, 6 registers
const TIM8_DBA: u8 = 0x2C / 4;

/// `CC1IF` in `TIMx_SR` (written 0 to clear it, 1 leaves the other flags)
const CC1IF: u32 = 1 << 1;

/// Sets the timer, the DMA streams and the engine's interrupt up, once at boot (the peripherals
/// taken: nobody else uses them). The STEP and DIR pins are the GPIO outputs of the step actuator
pub fn init(
    _tim8: embassy_stm32::Peri<'static, embassy_stm32::peripherals::TIM8>,
    _dma_burst: embassy_stm32::Peri<'static, embassy_stm32::peripherals::DMA2_CH1>,
    _dma_e: embassy_stm32::Peri<'static, embassy_stm32::peripherals::DMA2_CH3>,
    _dma_b: embassy_stm32::Peri<'static, embassy_stm32::peripherals::DMA2_CH4>,
    _dma_d: embassy_stm32::Peri<'static, embassy_stm32::peripherals::DMA2_CH7>,
) {
    use pac::timer::vals;
    embassy_stm32::rcc::enable_and_reset::<embassy_stm32::peripherals::TIM8>();
    let t8 = pac::TIM8;

    // Up-counting, preloaded, the burst from ARR, the event interrupt, the compares of the ports
    // as DMA requests (at the compare, not at the update)
    t8.psc().write_value(0);
    t8.cr1().write(|w| {
        w.set_arpe(true);
        w.set_urs(vals::Urs::ANY_EVENT);
    });
    t8.cr2().write(|w| w.set_ccds(vals::Ccds::ON_COMPARE));
    // Every channel frozen (a compare flag and its request, no output), preloaded
    for n in 0..2 {
        t8.ccmr_output(n).write(|w| {
            for k in 0..2 {
                w.set_ocpe(k, true);
                w.set_ocm(k, vals::Ocm::FROZEN);
            }
        });
    }
    t8.dcr().write(|w| {
        w.set_dba(TIM8_DBA);
        w.set_dbl((MASTER_WORDS - 1) as u8);
    });
    t8.dier().write(|w| w.set_ccie(0, true));

    // The peripheral side of the streams (the clock of DMA2 is on since embassy's init)
    let dma = pac::DMA2;
    dma.st(DMA_BURST).par().write_value(t8.dmar().as_ptr() as u32);
    for (stream, bsrr) in DMA_PORTS.iter().zip(port_bsrr()) {
        dma.st(*stream).par().write_value(bsrr);
    }

    // The engine's interrupt: level 0, alone with the step ticker (which only runs the homing
    // while the engine is stopped)
    embassy_stm32::interrupt::TIM8_CC.set_priority(super::irq_priority::STEP_ENGINE);
    // SAFETY: its handler is below
    unsafe { embassy_stm32::interrupt::TIM8_CC.enable() };
}

/// The step engine of the board ([StepEngineHw]): TIM8 and its DMA streams
pub struct MksStepEngine;

impl MksStepEngine {
    /// A DMA stream of `words` per entry from `ring` into its peripheral, circular (stopped first:
    /// a stream is only set up disabled, its flags cleared)
    #[inline]
    fn arm(stream: usize, ring: u32, words: usize, size: pac::dma::vals::Size) {
        let dma = pac::DMA2;
        let st = dma.st(stream);
        st.cr().write(|_| {});
        let mut spins = 64;
        while spins > 0 && st.cr().read().en() {
            spins -= 1;
        }
        dma.ifcr(stream / 4).write(|w| {
            let n = stream % 4;
            w.set_tcif(n, true);
            w.set_htif(n, true);
            w.set_teif(n, true);
            w.set_dmeif(n, true);
            w.set_feif(n, true);
        });
        st.m0ar().write_value(ring);
        st.ndtr().write(|w| w.set_ndt((words * STEP_ENGINE_RING_ENTRIES) as u16));
        st.cr().write(|w| {
            w.set_chsel(DMA_CHANNEL);
            w.set_dir(pac::dma::vals::Dir::MEMORY_TO_PERIPHERAL);
            w.set_circ(true);
            w.set_minc(true);
            w.set_psize(size);
            w.set_msize(size);
            w.set_pl(pac::dma::vals::Pl::VERY_HIGH);
            w.set_en(true);
        });
    }

    /// Stops a stream
    #[inline]
    fn disarm(stream: usize) {
        pac::DMA2.st(stream).cr().modify(|w| w.set_en(false));
    }
}

const _: () = assert!(
    MASTER_WORDS * STEP_ENGINE_RING_ENTRIES <= u16::MAX as usize,
    "STEP_ENGINE_RING_ENTRIES: the DMA counts the words of the ring in 16 bits"
);

impl StepEngineHw for MksStepEngine {
    const NEW: Self = Self;
    type Encoder = MksEncoder;

    #[inline(always)]
    fn ring(&mut self) -> &mut Ring {
        // SAFETY: only the engine's interrupt holds the handle (see `StepEngineHw`)
        unsafe { &mut *RING.0.get() }
    }

    fn start(&mut self) {
        let t8 = pac::TIM8;
        let ring = self.ring();
        // Entry 0 to the active registers, entry 1 to the preload ones (the burst plays from entry
        // 2 on: the first slot of the ring). The ports from entry 0: written at their compares
        for (index, update) in [(0u32, true), (1, false)] {
            let master = ring.master[burst_slot(index, STEP_ENGINE_RING_ENTRIES)];
            t8.arr().write_value(pac::timer::regs::ArrCore(master[0] as u32));
            t8.rcr().write_value(pac::timer::regs::RcrAdv(master[1] as u32));
            for k in 0..4 {
                t8.ccr(k).write_value(pac::timer::regs::Ccr1ch(master[2 + k] as u32));
            }
            if update {
                t8.cnt().write_value(pac::timer::regs::CntCore(0));
                t8.egr().write(|w| w.set_ug(true));
            }
        }
        // The burst index back to its first register
        t8.dcr().write(|w| {
            w.set_dba(TIM8_DBA);
            w.set_dbl((MASTER_WORDS - 1) as u8);
        });
        t8.sr().write_value(pac::timer::regs::SrAdv(0));
        core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
        Self::arm(DMA_BURST, ring.master.as_ptr() as u32, MASTER_WORDS, pac::dma::vals::Size::BITS16);
        for (stream, port) in DMA_PORTS.iter().zip(ring.ports.iter()) {
            Self::arm(*stream, port.as_ptr() as u32, 1, pac::dma::vals::Size::BITS32);
        }
        t8.dier().modify(|w| {
            w.set_ude(true);
            for k in 1..4 {
                w.set_ccde(k, true);
            }
        });
        t8.cr1().modify(|w| w.set_cen(true));
    }

    fn stop(&mut self) {
        let t8 = pac::TIM8;
        // The writes of the ports of the entry playing done first (the engine may stop at the
        // start of the STOP, which ends a pulse): their compares passed, and the transfers
        let mut spins = 64;
        while spins > 0 && t8.cnt().read().cnt() < PORT_WRITTEN {
            spins -= 1;
        }
        t8.cr1().modify(|w| w.set_cen(false));
        // A burst in flight ends first (6 transfers at most): the timer would keep the index of
        // the register it reached
        let burst = pac::DMA2.st(DMA_BURST);
        let mut spins = 64;
        while spins > 0 && burst.ndtr().read().ndt() as usize % MASTER_WORDS != 0 {
            spins -= 1;
        }
        t8.dier().modify(|w| {
            w.set_ude(false);
            for k in 1..4 {
                w.set_ccde(k, false);
            }
        });
        Self::disarm(DMA_BURST);
        for stream in DMA_PORTS {
            Self::disarm(stream);
        }
    }

    /// From the burst's stream: 6 half-words per entry, the burst of entry `n + 1` loaded while
    /// `n` plays
    #[inline(always)]
    fn active_index(&self) -> u32 {
        let left = pac::DMA2.st(DMA_BURST).ndtr().read().ndt() as u32;
        ((MASTER_WORDS as u32 * STEP_ENGINE_RING_ENTRIES as u32 - left) / MASTER_WORDS as u32) & (STEP_ENGINE_RING_ENTRIES as u32 - 1)
    }

    #[inline(always)]
    fn pend() {
        embassy_stm32::interrupt::TIM8_CC.pend();
    }

    /// The levels of the STEP pins (edge mode: the next step is the other edge) from the output
    /// registers of the ports: the step ticker may have stepped them since the last train
    fn sync(&mut self, encoder: &mut MksEncoder) {
        let odr = |port: pac::gpio::Gpio| port.odr().read().0 as u16;
        encoder.sync_levels([odr(pac::GPIOE), odr(pac::GPIOB), odr(pac::GPIOD)]);
    }
}

unsafe extern "Rust" {
    fn step_engine_irq(event: bool);
}

/// The engine's interrupt: the event compare of TIM8 (`CC1`: its flag set), or pended
#[unsafe(no_mangle)]
#[allow(non_snake_case)]
unsafe extern "C" fn TIM8_CC() {
    let event = pac::TIM8.sr().read().0 & CC1IF != 0;
    pac::TIM8.sr().write_value(pac::timer::regs::SrAdv(!CC1IF));
    // SAFETY: the firmware's handler, called from this interrupt only
    unsafe { step_engine_irq(event) }
}
