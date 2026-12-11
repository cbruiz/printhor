//! On-target micro-benchmarks of the motion hot paths (feature `mcu-bench`), run by `M801`.
//!
//! The host benchmarks (`perf_bench`) run on a CPU with FPU: they rank the hot paths, but their
//! absolute times say little about a Cortex-M0+ without FPU nor hardware divide (SKR Mini E3),
//! where every float operation is a library call. These run on the board itself:
//! - an integer loop, to check the effective CPU speed (clock, flash wait states),
//! - the float primitives (`f32`/`f64` and the `Real` square and cube roots),
//! - the motion profile computation for pen-test-like segments,
//! - a micro-segment window (sampling + step interpolation), as the stepper task runs it.
//!
//! The executor is blocked while each benchmark runs (it yields in between): run it with the
//! machine idle. The step ticker interrupt (if running) is included in the times.
use crate::{hwa, motion};
use core::hint::black_box;
use hwa::math::Real;
use motion::{Constraints, HybridMotionProfile, MicroSegmentInterpolator, MotionProfile, SegmentSampler};

/// One result: name, value and unit
pub type BenchResult = (&'static str, u32, &'static str);

pub const NUM_BENCHES: usize = 25;

fn now_us() -> u64 {
    embassy_time::Instant::now().as_micros()
}

/// Runs `f` `n` times: nanoseconds per call
fn ns_per_op(n: u32, mut f: impl FnMut()) -> u32 {
    let t = now_us();
    for _ in 0..n {
        f();
    }
    let dt = now_us().saturating_sub(t);
    (dt * 1000 / n.max(1) as u64).min(u32::MAX as u64) as u32
}

/// The constraints of the pen-test moves (F7000) with the tuned jerk
fn constraints() -> Constraints {
    Constraints {
        v_max: Real::from_f32(116.7),
        a_max: Real::from_f32(2400.0),
        j_max: Real::from_f32(50000.0),
    }
}

fn profile(s: f32, v_i: f32, v_o: f32) -> Option<HybridMotionProfile> {
    profile_a(s, v_i, v_o, 0.0, 0.0)
}

/// With boundary accelerations (a chained junction: polynomial blend). Without motion chaining
/// they are ignored
fn profile_a(s: f32, v_i: f32, v_o: f32, _a_i: f32, _a_o: f32) -> Option<HybridMotionProfile> {
    HybridMotionProfile::compute(
        black_box(Real::from_f32(s)),
        black_box(Real::from_f32(v_i)),
        black_box(Real::from_f32(v_o)),
        #[cfg(feature = "with-motion-chaining")]
        black_box(Real::from_f32(_a_i)),
        #[cfg(feature = "with-motion-chaining")]
        black_box(Real::from_f32(_a_o)),
        &constraints(),
        false,
    )
    .ok()
}

/// Runs every benchmark, yielding to the executor between them
pub async fn run() -> [BenchResult; NUM_BENCHES] {
    let mut r: [BenchResult; NUM_BENCHES] = [("", 0, ""); NUM_BENCHES];
    let mut i = 0;
    let mut push_unit = |name: &'static str, value: u32, unit: &'static str| {
        if i < NUM_BENCHES {
            r[i] = (name, value, unit);
            i += 1;
        }
    };
    let pause = || embassy_time::Timer::after_millis(2);
    macro_rules! push {
        ($name:expr, $ns:expr $(,)?) => {
            push_unit($name, $ns, "ns/op")
        };
    }

    // ~5 instructions per iteration: ~80 ns at 64 MHz without flash stalls
    let mut x = 1u32;
    push!(
        "int lcg (~5 instr)",
        ns_per_op(20_000, || x = black_box(x).wrapping_mul(1664525).wrapping_add(1013904223)),
    );
    pause().await;

    let (mut a, b) = (1.2345f32, 1.0001f32);
    push!("f32 add", ns_per_op(5_000, || a = black_box(a) + black_box(b)));
    push!("f32 mul", ns_per_op(5_000, || a = black_box(a) * black_box(b)));
    push!("f32 div", ns_per_op(5_000, || a = black_box(a) / black_box(b)));
    let mut lt = 0u32;
    push!("f32 cmp", ns_per_op(5_000, || lt += (black_box(a) < black_box(b)) as u32));
    black_box(lt);
    pause().await;
    let (mut c, d) = (1.2345f64, 1.0001f64);
    push!("f64 mul", ns_per_op(2_000, || c = black_box(c) * black_box(d)));
    push!("f64 div", ns_per_op(2_000, || c = black_box(c) / black_box(d)));
    pause().await;
    let mut e = Real::from_f32(2.5);
    push!("Real sqrt", ns_per_op(2_000, || e = black_box(black_box(e).sqrt().unwrap_or(e))));
    push!("Real cbrt", ns_per_op(1_000, || e = black_box(black_box(e).cbrt())));
    pause().await;
    // The arithmetic of the math backend of the build (`Real`): the soft-float calls of f32, or
    // the 64-bit integer operations of the fixed point
    let (mut ra, rb) = (Real::from_f32(1.2345), Real::from_f32(1.0001));
    push!("Real add", ns_per_op(5_000, || ra = black_box(ra) + black_box(rb)));
    push!("Real mul", ns_per_op(5_000, || ra = black_box(ra) * black_box(rb)));
    push!("Real div", ns_per_op(2_000, || ra = black_box(ra) / black_box(rb)));
    let mut rlt = 0u32;
    push!("Real cmp", ns_per_op(5_000, || rlt += (black_box(ra) < black_box(rb)) as u32));
    let angle = Real::from_f32(1.0);
    push!("Real sin", ns_per_op(1_000, || ra = black_box(black_box(angle).sin())));
    black_box((x, a, c, e, ra, rlt));
    pause().await;

    // Pen-test segments (0.55 mm). Rest to rest, chained cruise, speed change, and a long move
    push!("profile 0.55mm 0->0", ns_per_op(20, || {
        black_box(profile(0.55, 0.0, 0.0));
    }));
    pause().await;
    push!("profile 0.55mm 60->60", ns_per_op(20, || {
        black_box(profile(0.55, 60.0, 60.0));
    }));
    pause().await;
    push!("profile 0.55mm 20->80", ns_per_op(20, || {
        black_box(profile(0.55, 20.0, 80.0));
    }));
    pause().await;
    push!("profile 50mm 0->0", ns_per_op(20, || {
        black_box(profile(50.0, 0.0, 0.0));
    }));
    pause().await;
    push!("profile 0.55mm blend 60->70", ns_per_op(20, || {
        black_box(profile_a(0.55, 60.0, 70.0, 800.0, 1000.0));
    }));
    pause().await;
    push!("profile 0.55mm blend 70->60", ns_per_op(20, || {
        black_box(profile_a(0.55, 70.0, 60.0, -1000.0, -800.0));
    }));
    pause().await;

    // Micro-segment windows of a 50 mm move, as the stepper task does them (2nd-order DDA)
    let (window_ns, windows) = match profile(50.0, 0.0, 0.0) {
        Some(p) => {
            let period_us =
                crate::tasks::task_stepper::STEPPER_PLANNER_MICROSEGMENT_PERIOD_US as u64;
            let tick_us = crate::tasks::task_stepper::STEPPER_PLANNER_CLOCK_PERIOD_US;
            let dir = hwa::make_vector_real!(x = 0.6, y = 0.8);
            let spm = hwa::make_vector_real!(x = 80.0, y = 80.0);
            let mut windows = 0u32;
            let t = now_us();
            let mut sampler = SegmentSampler::new_us(&p, period_us);
            let mut lin = MicroSegmentInterpolator::new(dir, p.end_pos(), spm);
            let mut v0 = p.eval_velocity(hwa::math::ZERO);
            while let Some(pos) = sampler.next() {
                let w = Real::from_lit(sampler.dt_us().max(1) as i64, 0);
                let v1 = sampler.current_speed();
                let _ = black_box(lin.advance_to_with_velocity(pos, w, v0, v1, tick_us));
                v0 = v1;
                windows += 1;
            }
            let dt = now_us().saturating_sub(t);
            ((dt * 1000 / windows.max(1) as u64).min(u32::MAX as u64) as u32, windows)
        }
        None => (0, 0),
    };
    push_unit("window sample+interp", window_ns, "ns/window");
    push_unit("windows measured", windows, "");
    pause().await;

    #[cfg(feature = "with-motion-chaining")]
    {
        let (per_move, per_chaining) = chaining();
        push_unit("chaining (pen, batched)", per_move, "ns/move");
        push_unit("chaining (pen, one)", per_chaining, "ns/chaining");
    }
    r
}

/// The planner on the pen-test: 0.55 mm moves along a gentle curve (3° turns) at F7000,
/// chained every 4 appended moves (as `MotionPlanner`). Returns the cost per appended move
/// (amortized) and of one chaining of the full queue (its window). The queue lives on the stack
/// of this (synchronous) function only.
#[cfg(feature = "with-motion-chaining")]
fn chaining() -> (u32, u32) {
    use hwa::controllers::motion_control::motion_ring_buffer::RingBuffer;
    use hwa::controllers::{PlanEntry, Segment};
    use hwa::HwiContract;
    let mutex = embassy_sync::mutex::Mutex::<
        <hwa::Contract as HwiContract>::MotionRingBufferMutexType,
        RingBuffer,
    >::new(RingBuffer::new());
    let Ok(mut rb) = mutex.try_lock() else {
        return (0, 0);
    };
    let n = (<hwa::Contract as HwiContract>::SEGMENT_QUEUE_SIZE as usize).min(20);
    let rest = Real::from_f32(2.5);
    // One full step of a 80 steps/mm XY machine
    let tol = Real::from_f32(core::f32::consts::SQRT_2 / 80.0);
    let mut chainings = 0u32;
    let t = now_us();
    for k in 0..n {
        let seg = Segment {
            speed_enter_su_s: rest,
            speed_exit_su_s: rest,
            accel_enter_su_s: hwa::math::ZERO,
            accel_exit_su_s: hwa::math::ZERO,
            speed_rest_su_s: rest,
            speed_target_su_s: constraints().v_max,
            displacement_su: Real::from_f32(0.55),
            speed_enter_constrained_su_s: constraints().v_max,
            speed_exit_constrained_su_s: constraints().v_max,
            proj_prev: Real::from_f32(if k == 0 { 1.0 } else { 0.9986 }),
            proj_next: Real::from_f32(0.9986),
            unit_vector_dir: hwa::make_vector_real!(x = 0.6, y = 0.8),
            src_pos: Default::default(),
            dest_pos: Default::default(),
            dest_world_pos: Default::default(),
            tool_power: hwa::math::ZERO,
            speed_programmed_su_s: hwa::math::ZERO,
            #[cfg(feature = "with-pressure-advance")]
            pressure_advance_k: Default::default(),
            constraints: constraints(),
        };
        rb.data[k] = PlanEntry::PlannedMove(seg, Default::default(), Default::default(), false, k as u32);
        rb.used += 1;
        if (k + 1) % 4 == 0 || k + 1 == n {
            let _ = motion::perform_motion_chaining_after_append(&mut rb, tol);
            chainings += 1;
        }
    }
    let per_move = now_us().saturating_sub(t) * 1000 / n.max(1) as u64;
    let t = now_us();
    let _ = black_box(motion::perform_motion_chaining_after_append(&mut rb, tol));
    let one = now_us().saturating_sub(t) * 1000;
    black_box(chainings);
    (per_move.min(u32::MAX as u64) as u32, one.min(u32::MAX as u64) as u32)
}

// The step interrupt on the board (`M801`, after the micro-benchmarks): its exact cost per tick and
// the step rate of Klipper's benchmark. It owns the step ticker meanwhile, so it only runs with the
// motion frozen and the motors parked (see `MotionPlanner::run_parked`): its windows step with the
// drivers disabled.

/// A run of the step rate benchmark is in progress: its first idle tick ends it (see
/// [on_idle_tick])
static RUN: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
/// When the last run ended (µs since boot, low 32 bits): set by [on_idle_tick]
static RUN_END_US: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// The ticker period (cycles) set back when a run ends: idle ticks at a period shorter than their
/// cost would take the whole CPU, and the run could never be seen to end
static SAFE_PERIOD: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// From the idle ticks of the step executor (feature `mcu-bench`): a load and a branch while no
/// run is in progress
#[inline(always)]
pub fn on_idle_tick() {
    if RUN.load(core::sync::atomic::Ordering::Relaxed) {
        end_run();
    }
}

/// The first idle tick after the window of a run: its end time, and the period of the build back
#[inline(never)]
fn end_run() {
    use hwa::HwiContract;
    RUN_END_US.store(now_us() as u32, core::sync::atomic::Ordering::Relaxed);
    hwa::Contract::set_ticker_period_cycles(SAFE_PERIOD.load(core::sync::atomic::Ordering::Relaxed));
    RUN.store(false, core::sync::atomic::Ordering::Release);
}

/// The most motors whose cost per tick is measured (the kinds of tick of `M800`)
pub const MAX_BENCH_MOTORS: usize = 4;

/// What [step_interrupt] measured. Cycles of the processor clock (`clock_hz`)
#[derive(Clone, Copy, Default)]
pub struct StepInterruptReport {
    pub clock_hz: u32,
    /// The period of the ticker of the build (cycles)
    pub period: u32,
    /// What the step interrupt takes per tick, exception entry and exit included: idle (no window
    /// to run), then with 1 to [MAX_BENCH_MOTORS] motors stepping on every tick. Zero: not measured
    /// (fewer motors)
    pub cycles: [u32; MAX_BENCH_MOTORS + 1],
    /// Klipper's benchmark: for 1 and 3 steppers (fewer if the machine has fewer motors), the
    /// shortest ticker period (cycles) at which every motor steps on every tick and no tick is
    /// lost. `(steppers, cycles)`, `(0, 0)` when not measured
    pub interval: [(u8, u32); 2],
}

/// Why [step_interrupt] could not measure
pub enum StepInterruptSkip {
    /// The step ticker of this board is not a cycle counter of the core that runs M801 (native,
    /// the motion on a core of its own)
    NoCycleClock,
    /// The laser or the spindle is on: the windows of the benchmark would switch its power
    CutterOn,
}

/// The motors stepped by the benchmark, `n` of them: X, Y and Z first (Klipper's 3 steppers),
/// then the extruder and the rest
fn bench_motors(n: usize) -> hwa::CoordSel {
    let mut motors = hwa::CoordSel::empty();
    let mut taken = 0;
    for extruder_pass in [false, true] {
        for axis in hwa::CoordSel::all_axis().iter() {
            #[cfg(feature = "with-e-axis")]
            let is_extruder = axis == hwa::CoordSel::E;
            #[cfg(not(feature = "with-e-axis"))]
            let is_extruder = false;
            if is_extruder == extruder_pass && taken < n {
                motors.set(axis, true);
                taken += 1;
            }
        }
    }
    motors
}

/// The motors of the machine
fn num_motors() -> usize {
    hwa::CoordSel::all_axis().iter().count()
}

/// Ticks of every window of the benchmark are a multiple of this: as many steps per motor. Their
/// drivers are disabled, but some count the steps anyway (TMC2209): a whole number of electrical
/// cycles (4 full steps, 1024 steps at 256 microsteps, half the toggles without `dedge`) leaves
/// their microstep position as it was, so the motors do not jump when enabled again
const STEPS_QUANTUM: u32 = 2048;

/// A window of `ticks` ticks in which every motor of `motors` steps on every tick (its DDA carries
/// on every tick). With no driver to enable, and backwards
fn bench_window(motors: hwa::CoordSel, ticks: u32) -> hwa::controllers::StepPlan {
    use hwa::controllers::motion_control::{DDA_HALF, MultiTimer};
    let mut timer = MultiTimer::new();
    timer.set_displace_width(ticks * crate::tasks::task_stepper::STEPPER_PLANNER_CLOCK_PERIOD_US);
    let mut counts = hwa::math::TVector::new();
    for motor in motors.iter() {
        timer.set_channel_dda(motor, Some((DDA_HALF, u32::MAX, 0)));
        counts.set_coord(motor, Some(ticks));
    }
    timer.set_max_count(&counts);
    hwa::controllers::StepPlan::from(
        0,
        #[cfg(feature = "with-motion-broadcast")]
        hwa::MotionDelta::new(),
        timer,
        hwa::CoordSel::empty(),
        hwa::CoordSel::empty(),
    )
}

/// The integer loop of [run] (the LCG of the first micro-benchmark): µs for `n` iterations, the
/// executor blocked
fn spin_us(n: u32) -> u64 {
    let mut x = 1u32;
    let t = now_us();
    for _ in 0..n {
        x = black_box(x).wrapping_mul(1664525).wrapping_add(1013904223);
    }
    let dt = now_us().saturating_sub(t);
    black_box(x);
    dt
}

/// The integer loop run with the ticker in a state, the shortest of a few tries (anything else
/// only adds time): `motors` stepping on every tick of a window that outlasts the loop, or idle
/// ticks (`motors` empty), or no ticker (`None`)
async fn spin_with_ticker(motors: Option<hwa::CoordSel>, iterations: u32, ticks: u32) -> u64 {
    use hwa::controllers::motion_control::{STEP_DRIVER, pause_ticker, resume_ticker};
    let mut best = u64::MAX;
    for _ in 0..3 {
        if let Some(motors) = motors {
            if !motors.is_empty() {
                STEP_DRIVER.push_plan(bench_window(motors, ticks)).await;
            }
            resume_ticker();
        }
        best = best.min(spin_us(iterations));
        if motors.is_some() {
            STEP_DRIVER.flush().await;
            pause_ticker();
        }
        embassy_time::Timer::after_millis(2).await;
    }
    best
}

/// One run of Klipper's benchmark: a window of `ticks` ticks stepping `motors` on every tick, at
/// a ticker period of `period` cycles. Whether it kept the period: no tick lost, its first idle
/// tick on time within a thousandth and the time-stamp resolution
async fn keeps_period(motors: hwa::CoordSel, ticks: u32, period: u32, clock_hz: u32) -> bool {
    use core::sync::atomic::Ordering;
    use hwa::HwiContract;
    use hwa::controllers::motion_control::{STEP_DRIVER, pause_ticker, resume_ticker};
    STEP_DRIVER.push_plan(bench_window(motors, ticks)).await;
    RUN.store(true, Ordering::Release);
    hwa::Contract::set_ticker_period_cycles(period);
    let start = now_us() as u32;
    resume_ticker();
    // Bounded: the window ends, its first idle tick sets the period of the build back
    let flushed = embassy_time::with_timeout(embassy_time::Duration::from_secs(2), STEP_DRIVER.flush()).await;
    // Not ended by its idle tick (timed out). A load and a store: no read-modify-write atomics on
    // the Cortex-M0+ (if the tick comes in between, both set the same period)
    if RUN.load(Ordering::Acquire) {
        RUN.store(false, Ordering::Release);
        hwa::Contract::set_ticker_period_cycles(SAFE_PERIOD.load(Ordering::Relaxed));
    }
    pause_ticker();
    if flushed.is_err() {
        return false;
    }
    let wall_us = RUN_END_US.load(Ordering::Acquire).wrapping_sub(start) as u64;
    // The window and its first idle tick, at the period
    let expected_us = (ticks as u64 + 1) * period as u64 * 1_000_000 / clock_hz as u64;
    wall_us * 1000 <= expected_us * 1001 + 4000
}

/// Whether `motors` keep `period` (see [keeps_period]) in one of two runs: another interrupt (USB,
/// the heaters) can only make a run lose ticks, never save them
async fn keeps_period_retried(motors: hwa::CoordSel, ticks: u32, period: u32, clock_hz: u32) -> bool {
    for _ in 0..2 {
        if keeps_period(motors, ticks, period, clock_hz).await {
            return true;
        }
        embassy_time::Timer::after_millis(2).await;
    }
    false
}

/// The shortest period (cycles) at which `motors` step on every tick without losing ticks: a
/// bisection between `fails` (too short) and `keeps` (long enough). 0 when even `keeps` loses ticks
async fn shortest_period(motors: hwa::CoordSel, mut fails: u32, mut keeps: u32, clock_hz: u32) -> u32 {
    const TICKS: u32 = 2 * STEPS_QUANTUM;
    if !keeps_period_retried(motors, TICKS, keeps, clock_hz).await {
        return 0;
    }
    while keeps - fails > (keeps / 256).max(1) {
        let mid = fails + (keeps - fails) / 2;
        match keeps_period_retried(motors, TICKS, mid, clock_hz).await {
            true => keeps = mid,
            false => fails = mid,
        }
        embassy_time::Timer::after_millis(2).await;
    }
    keeps
}

/// Measures the step interrupt (see [StepInterruptReport]). The caller freezes the motion and
/// parks the motors first (see `MotionPlanner::run_parked`): this owns the ticker meanwhile, and
/// leaves it paused, at the period of the build, and the step executor applying the enable and
/// direction flags of the next window again.
///
/// - **The cost per tick** comes from the slowdown of an integer loop (the executor blocked) with
///   the ticker running against the ticker paused, at the period of the build: everything the
///   interrupt takes from the CPU (exception entry and exit, flash refetch after the return),
///   which `M800`'s cycle clock does not see whole. Idle, and with 1 to 4 motors stepping on every
///   tick.
/// - **Klipper's benchmark** (<https://www.klipper3d.org/Benchmarks.html>): the shortest step
///   interval at which 1 and 3 steppers step without the MCU falling behind; `steppers × clock /
///   interval` steps/s. The ticker steps every motor on every tick, so its interval is the ticker
///   period: it is shortened until ticks are lost (a window takes longer than its ticks).
pub async fn step_interrupt() -> Result<StepInterruptReport, StepInterruptSkip> {
    use core::sync::atomic::Ordering;
    use hwa::HwiContract;
    use hwa::controllers::motion_control::STEP_DRIVER;
    if cfg!(any(feature = "with-motion-core", feature = "with-motion-broadcast")) {
        return Err(StepInterruptSkip::NoCycleClock);
    }
    let period = hwa::Contract::ticker_period_cycles();
    if period <= 2 {
        return Err(StepInterruptSkip::NoCycleClock);
    }
    if matches!(
        STEP_DRIVER.applied_tools().cutter,
        Some(hwa::controllers::CutterState::Clockwise(_) | hwa::controllers::CutterState::CounterClockwise(_))
    ) {
        return Err(StepInterruptSkip::CutterOn);
    }
    let clock_hz = hwa::Contract::PROCESSOR_SYS_CK_MHZ;
    SAFE_PERIOD.store(period, Ordering::Relaxed);
    // The replies written so far (the micro-benchmarks) leave first: their USB interrupts would
    // otherwise run in the middle of the measures
    embassy_time::Timer::after_millis(50).await;
    let mut report = StepInterruptReport {
        clock_hz,
        period,
        ..Default::default()
    };

    // The cost per tick. The loop lasts ~20 ms, and the windows twice as long
    let probe = 10_000;
    let iterations = (probe as u64 * 20_000 / spin_us(probe).max(1)).clamp(probe as u64, 4_000_000) as u32;
    let paused = spin_with_ticker(None, iterations, 0).await;
    let loop_cycles = paused * clock_hz as u64 / 1_000_000;
    let ticks = (2 * loop_cycles / period as u64 + 1).div_ceil(STEPS_QUANTUM as u64) as u32 * STEPS_QUANTUM;
    let motors = num_motors().min(MAX_BENCH_MOTORS);
    for n in 0..=motors {
        let running = spin_with_ticker(Some(bench_motors(n)), iterations, ticks).await;
        // The share of the CPU the interrupt took, times the period
        report.cycles[n] =
            (period as u64 * running.saturating_sub(paused) / running.max(1)).min(u32::MAX as u64) as u32;
    }

    // Klipper's benchmark: from the cost per tick (the shortest period is about it), between half
    // of it (fails) and the period of the build (keeps)
    let steppers = [1usize.min(motors), 3usize.min(motors)];
    for (slot, n) in steppers.iter().enumerate() {
        if *n == 0 || (slot > 0 && *n == steppers[0]) {
            continue;
        }
        let cost = report.cycles[*n].max(16);
        let keeps = period.max(cost * 2);
        let interval = shortest_period(bench_motors(*n), cost / 2, keeps, clock_hz).await;
        report.interval[slot] = (*n as u8, interval);
    }

    hwa::Contract::set_ticker_period_cycles(period);
    // The next window enables its drivers and sets its directions again
    STEP_DRIVER.reset();
    Ok(report)
}
