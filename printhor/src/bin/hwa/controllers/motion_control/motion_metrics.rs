//! Motion execution metrics (feature `motion-metrics`), reported by `M800` (`M800 S0` resets).
//!
//! They locate where the motion fluidity is lost on a given board:
//! - **Step ticker** (ISR): its CPU load, and the ticks it found nothing to step while a move was
//!   in progress (*stalls*: the motor stops because the stepper task did not deliver the next
//!   micro-segment in time). Timed in processor cycles with the cycle clock of the ticker
//!   (SysTick, see `HwiContract::ticker_elapsed_cycles`): two register reads per tick. Per kind of
//!   tick (idle, a window without a step, steps on 1, 2, 3 and 4 or more motors), how long it
//!   took, and how late it started (the *entry*: the exception entry, and any delay by a critical
//!   section in thread mode or another interrupt), and the ticks lost (delayed past a whole
//!   period).
//! - **Stepper task**: per segment, the cost of the motion profile and of the micro-segment
//!   interpolation, the time blocked on a full step queue (good: it is ahead) and the planned motion
//!   time against the wall-clock time it took.
//! - **Planner**: the cost of scheduling a move (motion chaining included), how often it waited on a
//!   full segment queue (good: it is ahead) and how often the stepper took a segment with nothing
//!   queued behind it (no look-ahead: it must stop at its end).
//!
//! Every counter lives in a critical-section mutex: on the Cortex-M0+ (SKR Mini E3) there are no
//! atomic read-modify-write instructions. The step ticker already runs in a critical section, so
//! its update costs only the two cycle reads and a few additions.
//!
//! Without the feature, every function is an empty inline stub.

/// The kinds of step tick the metrics tell apart (see [TICK_KIND_NAMES])
#[allow(unused)]
pub const TICK_KINDS: usize = 6;

/// The kinds of step tick, as `M800` names them: no plan to run (`idle`), a window without a step
/// in this tick (`s0`), steps on 1, 2, 3 and 4 or more motors (`s1` to `s4`)
#[allow(unused)]
pub const TICK_KIND_NAMES: [&str; TICK_KINDS] = ["idle", "s0", "s1", "s2", "s3", "s4"];

#[cfg(feature = "motion-metrics")]
mod imp {
    use super::TICK_KINDS;
    use core::cell::RefCell;
    use core::sync::atomic::{AtomicBool, Ordering};
    use critical_section::Mutex as CsMutex;

    use crate::hwa;
    use hwa::HwiContract;

    /// Snapshot of the metrics. Times in µs unless stated otherwise
    #[derive(Clone, Copy, Default)]
    pub struct MotionMetrics {
        /// When the metrics were reset (µs since boot)
        pub since_us: u64,

        // Step ticker (ISR)
        pub isr_ticks: u32,
        /// Cycles inside the ticks of each kind (see [TICK_KINDS]): from the start of `do_tick`
        /// to its end
        pub tick_cycles: [u64; TICK_KINDS],
        /// Ticks of each kind
        pub tick_count: [u32; TICK_KINDS],
        /// Longest tick of each kind (cycles inside `do_tick`)
        pub tick_max: [u32; TICK_KINDS],
        /// Cycles from the tick to the start of `do_tick`: the shortest is the cost of the
        /// exception entry, anything above it a delay (a critical section in thread mode, another
        /// interrupt)
        pub entry_min: u32,
        pub entry_max: u32,
        pub entry_sum: u64,
        /// The ticks the ticker should have fired in its runs before the current one (see
        /// [ticker_resumed]): counted per run, as the board may stop and start it many times (see
        /// `HwiContract::TICKER_STOPS_WHEN_IDLE`)
        pub ticker_ticks: u64,
        /// When the current run of the ticker began (µs since boot), if it runs
        pub ticker_since_us: Option<u64>,
        /// When the ticker stopped for want of work while a move was in progress (µs since boot):
        /// a stall going on, without ticks to count it
        pub stalled_since_us: Option<u64>,
        /// Ticks without a micro-segment to execute while a move was in progress (those of the
        /// ticker stopped meanwhile included)
        pub stall_ticks: u32,
        /// Number of stalls (consecutive stall ticks count as one)
        pub stall_episodes: u32,

        // Stepper task (per segment)
        pub segments: u32,
        pub profile_us: u64,
        pub profile_max_us: u32,
        pub interp_us: u64,
        pub interp_max_us: u32,
        /// Time the stepper task waited on a full step queue (it was ahead: good)
        pub push_wait_us: u64,
        /// Sum of the planned (profile) motion time of the executed segments
        pub planned_us: u64,
        /// Sum of the wall-clock time from taking each segment to completing it
        pub wall_us: u64,
        /// Distance executed (µm, space units)
        pub distance_um: u64,
        /// Segments that ended at zero speed
        pub full_stops: u32,
        /// Gaps where the stepper waited for the next segment after finishing one
        pub starved_gaps: u32,
        pub starved_us: u64,

        // Planner
        pub plans: u32,
        pub plan_us: u64,
        pub plan_max_us: u32,
        pub chain_us: u64,
        pub chain_max_us: u32,
        /// Times the planner found the segment queue full (it was ahead: good)
        pub queue_full_waits: u32,
        /// Segments taken by the stepper with nothing queued behind them (no look-ahead)
        pub no_lookahead: u32,
        /// Minimum number of segments queued behind the one taken by the stepper
        pub min_lookahead: u8,
        /// Moves slowed down by the throughput slowdown (the planner could not keep up with them)
        pub slowdowns: u32,
        /// Sum and count of the average time the planner took to produce a move, sampled at each
        /// move (µs, see `RingBuffer::sample_move_period`)
        pub move_period_us: u64,
        pub move_periods: u32,
        /// Highest average time the planner took to produce a move (µs)
        pub move_period_max_us: u32,
    }

    static METRICS: CsMutex<RefCell<MotionMetrics>> = CsMutex::new(RefCell::new(MotionMetrics {
        since_us: 0,
        isr_ticks: 0,
        tick_cycles: [0; TICK_KINDS],
        tick_count: [0; TICK_KINDS],
        tick_max: [0; TICK_KINDS],
        entry_min: u32::MAX,
        entry_max: 0,
        entry_sum: 0,
        ticker_ticks: 0,
        ticker_since_us: None,
        stalled_since_us: None,
        stall_ticks: 0,
        stall_episodes: 0,
        segments: 0,
        profile_us: 0,
        profile_max_us: 0,
        interp_us: 0,
        interp_max_us: 0,
        push_wait_us: 0,
        planned_us: 0,
        wall_us: 0,
        distance_um: 0,
        full_stops: 0,
        starved_gaps: 0,
        starved_us: 0,
        plans: 0,
        plan_us: 0,
        plan_max_us: 0,
        chain_us: 0,
        chain_max_us: 0,
        queue_full_waits: 0,
        no_lookahead: 0,
        min_lookahead: u8::MAX,
        slowdowns: 0,
        move_period_us: 0,
        move_periods: 0,
        move_period_max_us: 0,
    }));

    /// A move is being executed (set by the stepper task): idle ticks are stalls
    static MOTION_ACTIVE: AtomicBool = AtomicBool::new(false);
    /// The previous tick was a stall (to count episodes). Accessed in critical sections
    static IN_STALL: AtomicBool = AtomicBool::new(false);
    /// The ticker stopped for want of work (see `HwiContract::TICKER_STOPS_WHEN_IDLE`): no tick
    /// counts the stalls meanwhile
    static TICKER_IDLE: AtomicBool = AtomicBool::new(false);

    #[inline]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    pub fn now_us() -> u64 {
        embassy_time::Instant::now().as_micros()
    }

    #[inline]
    fn sat_u32(v: u64) -> u32 {
        v.min(u32::MAX as u64) as u32
    }

    /// The ticks of the ticker in `us` (whole ticks: a run of the ticker cut at any time)
    fn ticks_in(us: u64) -> u64 {
        us * hwa::Contract::STEP_PLANNER_CLOCK_FREQUENCY as u64 / 1_000_000
    }

    /// The ticks of a run of the ticker `us` long up to now, stopped by its own last tick, which
    /// fired `elapsed` cycles ago: both ends of the run are on a tick, so its length is rounded to
    /// the nearest whole tick. Exact (the time-stamps and the work of the last tick are not
    /// counted as a tick) where the ticker is a cycle counter; to the nearest tick elsewhere
    fn run_ticks(us: u64, elapsed: u32) -> u64 {
        let period = hwa::Contract::ticker_period_cycles() as u64;
        match period > 2 {
            true => {
                let cycles = (us * hwa::Contract::PROCESSOR_SYS_CK_MHZ as u64 / 1_000_000).saturating_sub(elapsed as u64);
                (cycles + period / 2) / period
            }
            false => (us * hwa::Contract::STEP_PLANNER_CLOCK_FREQUENCY as u64 + 500_000) / 1_000_000,
        }
    }

    /// The cycle clock of the ticker at the start of `do_tick`: the cycles since the tick fired
    #[inline(always)]
    pub fn isr_entry_cycles() -> u32 {
        hwa::Contract::ticker_elapsed_cycles()
    }

    /// The kind of a tick (see [TICK_KIND_NAMES]) from what it stepped: `None` when idle
    #[inline(always)]
    fn tick_kind(stepped: Option<hwa::CoordSel>) -> usize {
        match stepped {
            None => 0,
            Some(channels) => {
                // The motors stepped, counted up to the last kind
                let mut bits = channels.bits();
                let mut kind = 1;
                while bits != 0 && kind < TICK_KINDS - 1 {
                    bits &= bits - 1;
                    kind += 1;
                }
                kind
            }
        }
    }

    /// From the step ticker, already in a critical section: `entry` is [isr_entry_cycles] at its
    /// start, `stepped` what it stepped (`None`: idle)
    #[inline]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    pub fn isr_tick(cs: critical_section::CriticalSection<'_>, entry: u32, stepped: Option<hwa::CoordSel>) {
        let end = hwa::Contract::ticker_elapsed_cycles();
        // The counter reloaded meanwhile: the tick outlasted what was left of its period
        let inside = match end >= entry {
            true => end - entry,
            false => end.wrapping_add(hwa::Contract::ticker_period_cycles()).wrapping_sub(entry),
        };
        let kind = tick_kind(stepped);
        let stalled = stepped.is_none() && MOTION_ACTIVE.load(Ordering::Relaxed);
        let mut m = METRICS.borrow_ref_mut(cs);
        m.isr_ticks = m.isr_ticks.wrapping_add(1);
        m.tick_cycles[kind] += inside as u64;
        m.tick_count[kind] = m.tick_count[kind].wrapping_add(1);
        m.tick_max[kind] = m.tick_max[kind].max(inside);
        m.entry_sum += entry as u64;
        m.entry_min = m.entry_min.min(entry);
        m.entry_max = m.entry_max.max(entry);
        if stalled {
            m.stall_ticks = m.stall_ticks.wrapping_add(1);
            if !IN_STALL.load(Ordering::Relaxed) {
                m.stall_episodes = m.stall_episodes.wrapping_add(1);
            }
        }
        IN_STALL.store(stalled, Ordering::Relaxed);
    }

    /// From the stepper task alone. With the ticker stopped for want of work, a move that begins
    /// begins a stall (until its first window starts the ticker again), and one that ends, ends it
    pub fn set_motion_active(active: bool) {
        if MOTION_ACTIVE.load(Ordering::Relaxed) == active {
            return;
        }
        let now = now_us();
        with(|m| {
            MOTION_ACTIVE.store(active, Ordering::Relaxed);
            if !TICKER_IDLE.load(Ordering::Relaxed) {
                return;
            }
            match active {
                true => {
                    m.stalled_since_us = Some(now);
                    if !IN_STALL.load(Ordering::Relaxed) {
                        m.stall_episodes = m.stall_episodes.wrapping_add(1);
                    }
                    IN_STALL.store(true, Ordering::Relaxed);
                }
                false => {
                    end_stall(m, now);
                    IN_STALL.store(false, Ordering::Relaxed);
                }
            }
        });
    }

    /// A stall with the ticker stopped ends at `now`: its ticks
    fn end_stall(m: &mut MotionMetrics, now: u64) {
        if let Some(since) = m.stalled_since_us.take() {
            m.stall_ticks = m.stall_ticks.saturating_add(sat_u32(ticks_in(now.saturating_sub(since))));
        }
    }

    fn with(f: impl FnOnce(&mut MotionMetrics)) {
        // What the closure takes is computed before the critical section: the compiler may
        // otherwise sink its arithmetic into it (soft-float calls are pure to LLVM), which held
        // the step ticker off for ~1300 cycles per segment on the SKR (Phase 0 of isr_plan.md)
        let f = core::hint::black_box(f);
        critical_section::with(|cs| f(&mut METRICS.borrow_ref_mut(cs)));
    }

    pub fn record_profile(us: u64) {
        with(|m| {
            m.profile_us += us;
            m.profile_max_us = m.profile_max_us.max(sat_u32(us));
        });
    }

    pub fn record_interp(us: u64) {
        with(|m| {
            m.interp_us += us;
            m.interp_max_us = m.interp_max_us.max(sat_u32(us));
        });
    }

    pub fn record_push_wait(us: u64) {
        with(|m| m.push_wait_us += us);
    }

    pub fn record_segment(planned_us: u64, wall_us: u64, distance_um: u64, full_stop: bool) {
        with(|m| {
            m.segments = m.segments.wrapping_add(1);
            m.planned_us += planned_us;
            m.wall_us += wall_us;
            m.distance_um += distance_um;
            if full_stop {
                m.full_stops = m.full_stops.wrapping_add(1);
            }
        });
    }

    /// The stepper took a segment with `behind` segments queued after it
    pub fn record_lookahead(behind: u8) {
        with(|m| {
            m.min_lookahead = m.min_lookahead.min(behind);
            if behind == 0 {
                m.no_lookahead = m.no_lookahead.wrapping_add(1);
            }
        });
    }

    pub fn record_starved_gap(us: u64) {
        with(|m| {
            m.starved_gaps = m.starved_gaps.wrapping_add(1);
            m.starved_us += us;
        });
    }

    pub fn record_plan(plan_us: u64, chain_us: u64) {
        with(|m| {
            m.plans = m.plans.wrapping_add(1);
            m.plan_us += plan_us;
            m.plan_max_us = m.plan_max_us.max(sat_u32(plan_us));
            m.chain_us += chain_us;
            m.chain_max_us = m.chain_max_us.max(sat_u32(chain_us));
        });
    }

    pub fn record_slowdown() {
        with(|m| m.slowdowns = m.slowdowns.wrapping_add(1));
    }

    pub fn record_move_period(us: u32) {
        with(|m| {
            if us > 0 {
                m.move_period_us += us as u64;
                m.move_periods = m.move_periods.wrapping_add(1);
            }
            m.move_period_max_us = m.move_period_max_us.max(us);
        });
    }

    pub fn record_queue_full_wait() {
        with(|m| m.queue_full_waits = m.queue_full_waits.wrapping_add(1));
    }

    pub fn reset() {
        let since_us = now_us();
        with(|m| {
            *m = MotionMetrics {
                since_us,
                min_lookahead: u8::MAX,
                entry_min: u32::MAX,
                // A run of the ticker, or a stall, in progress is counted from now on
                ticker_since_us: m.ticker_since_us.map(|_| since_us),
                stalled_since_us: m.stalled_since_us.map(|_| since_us),
                ..MotionMetrics::default()
            }
        });
    }

    /// The step ticker starts running: resumed (see `motion_control::resume_ticker`), or started
    /// again by a plan queued after it stopped for want of work, which ends a stall
    pub fn ticker_resumed() {
        let now = now_us();
        with(|m| {
            TICKER_IDLE.store(false, Ordering::Relaxed);
            if m.ticker_since_us.is_none() {
                m.ticker_since_us = Some(now);
            }
            end_stall(m, now);
        });
    }

    /// The step ticker stops: paused (see `motion_control::pause_ticker`), or `idle`, stopped by
    /// the executor for want of work (a stall when a move is in progress)
    pub fn ticker_paused(idle: bool) {
        // Stopped by its tick (before the board's pause): when that tick fired
        let elapsed = if idle { hwa::Contract::ticker_elapsed_cycles() } else { 0 };
        let now = now_us();
        with(|m| {
            TICKER_IDLE.store(idle, Ordering::Relaxed);
            if let Some(since) = m.ticker_since_us.take() {
                let us = now.saturating_sub(since);
                m.ticker_ticks += if idle { run_ticks(us, elapsed) } else { ticks_in(us) };
            }
            // A stall goes on until the ticker starts again, or ends with the motion (its last
            // tick, a stall, counted its episode)
            match idle && MOTION_ACTIVE.load(Ordering::Relaxed) {
                true => m.stalled_since_us = Some(now),
                false => end_stall(m, now),
            }
        });
    }

    impl MotionMetrics {
        /// The ticks the ticker should have fired up to `now_us`, in its runs
        pub fn ticker_expected_ticks(&self, now_us: u64) -> u64 {
            self.ticker_ticks + self.ticker_since_us.map_or(0, |since| ticks_in(now_us.saturating_sub(since)))
        }

        /// The ticks lost up to `now_us`: those the ticker should have fired while it ran and did
        /// not (a tick delayed past a whole period by a critical section in thread mode or another
        /// interrupt; SysTick keeps one pending). Up to one tick per report too few: the run in
        /// progress is counted up to `now_us`, maybe in the middle of a period
        pub fn lost_ticks(&self, now_us: u64) -> u64 {
            self.ticker_expected_ticks(now_us).saturating_sub(self.isr_ticks as u64)
        }

        /// The cycles the step interrupt took: those inside `do_tick` and the exception entry of
        /// every tick (its shortest entry: the rest of an entry is a delay, not work). Only the
        /// exception return is not counted
        pub fn isr_cycles(&self) -> u64 {
            let entry = match self.isr_ticks > 0 {
                true => self.entry_min as u64 * self.isr_ticks as u64,
                false => 0,
            };
            self.tick_cycles.iter().sum::<u64>() + entry
        }

        /// The longest tick (cycles): the longest one inside `do_tick`, with the exception entry
        pub fn isr_max_cycles(&self) -> u32 {
            let inside = self.tick_max.iter().copied().max().unwrap_or(0);
            match self.isr_ticks > 0 {
                true => inside.saturating_add(self.entry_min),
                false => 0,
            }
        }
    }

    pub fn snapshot() -> MotionMetrics {
        critical_section::with(|cs| *METRICS.borrow_ref(cs))
    }
}

#[cfg(feature = "motion-metrics")]
pub use imp::*;

#[cfg(not(feature = "motion-metrics"))]
mod stubs {
    #[inline(always)]
    pub fn now_us() -> u64 {
        0
    }
    #[inline(always)]
    pub fn isr_entry_cycles() -> u32 {
        0
    }
    #[inline(always)]
    pub fn isr_tick(
        _cs: critical_section::CriticalSection<'_>,
        _entry: u32,
        _stepped: Option<crate::hwa::CoordSel>,
    ) {
    }
    #[inline(always)]
    pub fn ticker_resumed() {}
    #[inline(always)]
    pub fn ticker_paused(_idle: bool) {}
    #[inline(always)]
    pub fn set_motion_active(_active: bool) {}
    #[inline(always)]
    pub fn record_profile(_us: u64) {}
    #[inline(always)]
    pub fn record_interp(_us: u64) {}
    #[inline(always)]
    pub fn record_push_wait(_us: u64) {}
    #[inline(always)]
    pub fn record_segment(_planned_us: u64, _wall_us: u64, _distance_um: u64, _full_stop: bool) {}
    #[inline(always)]
    pub fn record_lookahead(_behind: u8) {}
    #[inline(always)]
    pub fn record_starved_gap(_us: u64) {}
    #[inline(always)]
    pub fn record_plan(_plan_us: u64, _chain_us: u64) {}
    #[inline(always)]
    pub fn record_queue_full_wait() {}
    #[inline(always)]
    pub fn record_slowdown() {}
    #[inline(always)]
    pub fn record_move_period(_us: u32) {}
}

#[cfg(not(feature = "motion-metrics"))]
pub use stubs::*;
