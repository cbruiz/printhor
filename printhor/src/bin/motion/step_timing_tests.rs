//! Step timing regularity (host): the step pulses the executor emits, tick by tick, for segments
//! run through the same pipeline as `task_stepper` (profile, sampler, interpolator with the start
//! offset of the motors, step plan and the window closing rule of the executor).
//!
//! Each step is compared with its ideal time: when the exact position of its axis along the path
//! crosses the half step (the reference is computed in `f64`; the pipeline runs in `Real`, as the
//! firmware). The timing error of a regular step train changes by about one tick from a step to
//! the next (the tick quantization). A jump of a whole step period is a discontinuity of the step
//! train, as seen on the boards with a logic analyzer (2026-11-27, MKS Robin Nano): a step period
//! 2-3 times the nominal one, or two steps one tick apart, on segmented paths. Its cause was the
//! redirection of a segment by a whole step when the deviation of the motors came out as
//! ±(½ + ε) step (see [crate::motion::split_start_deviation]).
use crate::hwa;
use crate::motion::{
    Constraints, HybridMotionProfile, MicroSegmentInterpolator, MotionProfile, MotorPosition,
    SegmentSampler, split_start_deviation,
};
use hwa::CoordSel;
use hwa::controllers::StepPlan;
use hwa::math::{self, Real, TVector};

/// The step clock (µs) and the sampling period (µs) of the tests: the MKS Robin Nano at 100 kHz
/// (where the step train jumps were captured with a logic analyzer) and 500 Hz. The board default
/// is now 200 kHz: a finer tick only makes the quantization smaller
const TICK_US: u32 = 10;
const PERIOD_US: u64 = 2_000;
/// Steps per mm (MKS defaults: 50 units/mm x 2 micro-steps): 3 decimals G-code puts one segment
/// end in ten on a half step
const SPM: f64 = 100.0;
/// Largest jump of the timing error between consecutive steps of a regular train (µs): the tick
/// quantization of both steps and the rounding of the DDA rates. A discontinuity jumps a whole
/// step period (at least 52 us on these tests, at 190 mm/s)
const MAX_REGULAR_JUMP_US: f64 = 3.0 * TICK_US as f64;

fn real(v: f64) -> Real {
    Real::from_f32(v as f32)
}

fn vec_xy(x: f64, y: f64) -> TVector<Real> {
    let mut v = TVector::new();
    v.set_coord(CoordSel::X, Some(real(x)));
    v.set_coord(CoordSel::Y, Some(real(y)));
    v
}

fn constraints(v: f64, a: f64, j: f64) -> Constraints {
    Constraints {
        v_max: real(v),
        a_max: real(a),
        j_max: real(j),
    }
}

fn profile(len: Real, v_in: f64, v_out: f64, c: &Constraints) -> HybridMotionProfile {
    HybridMotionProfile::compute(
        len,
        real(v_in),
        real(v_out),
        #[cfg(feature = "with-motion-chaining")]
        math::ZERO,
        #[cfg(feature = "with-motion-chaining")]
        math::ZERO,
        c,
        false,
    )
    .expect("profile")
}

/// Runs the windows of a segment (sampled every `period_us`) through the executor (one tick per
/// interrupt; a window closes once its width has elapsed and no step is pending).
/// `on_step(axis index, global tick)`
fn execute_segment(
    interp: &mut MicroSegmentInterpolator,
    profile: &HybridMotionProfile,
    period_us: u64,
    enable: CoordSel,
    dir_fwd: CoordSel,
    tick: &mut u64,
    mut on_step: impl FnMut(usize, u64),
) {
    let mut sampler = SegmentSampler::new_us(profile, period_us);
    let mut v0 = profile.eval_velocity(math::ZERO);
    while let Some(pos) = sampler.next() {
        let width = sampler.dt_us().max(1) as u32;
        let v1 = sampler.current_speed();
        interp
            .advance_to_with_velocity(pos, Real::from_lit(width as i64, 0), v0, v1, TICK_US)
            .expect("advance");
        v0 = v1;
        let mut plan = StepPlan::from(
            0,
            #[cfg(feature = "with-motion-broadcast")]
            hwa::MotionDelta::new(),
            *interp.state(),
            enable,
            dir_fwd,
        );
        let mut t_in = 0u32;
        loop {
            t_in += 1;
            *tick += 1;
            if let Some(ch) = plan.next(TICK_US) {
                for (i, axis) in [CoordSel::X, CoordSel::Y].into_iter().enumerate() {
                    if ch.contains(axis) {
                        on_step(i, *tick);
                    }
                }
            }
            if t_in * TICK_US >= width && !plan.has_pending_steps() {
                break;
            }
        }
    }
}

/// The outcome of a run: the step ticks of X and Y and the segments redirected by whole steps
struct Run {
    ticks: [Vec<u64>; 2],
    redirected: usize,
}

/// Runs a polyline (space coordinates, mm) as `task_stepper` does, in the firmware arithmetic:
/// the motor position (`MotorPosition`), the deviation of each segment start split into whole
/// steps (redirection) and fraction (start offset), and each segment at the entry/exit speeds of
/// `speeds(segment index)`, sampled every `period_us`
fn run_like_the_stepper(
    points: &[(f64, f64)],
    speeds: impl Fn(usize) -> (f64, f64),
    c: &Constraints,
    period_us: u64,
) -> Run {
    let spu = vec_xy(SPM, SPM);
    let space = |p: (f64, f64)| vec_xy(p.0, p.1);
    let mut motor_position = MotorPosition::new();
    let mut real_pos = space(points[0]);
    let mut ticks: [Vec<u64>; 2] = [Vec::new(), Vec::new()];
    let mut tick: u64 = 0;
    let mut redirected = 0;
    for (si, w) in points.windows(2).enumerate() {
        let (mut src, dest) = (space(w[0]), space(w[1]));
        motor_position.sync(&real_pos, &spu);
        let offset = src - real_pos;
        let mut whole: TVector<Real> = TVector::new();
        let mut fraction: TVector<Real> = TVector::new();
        let mut any_whole = false;
        offset.foreach_values(|coord, o| {
            if let Some(s) = spu.get_coord(coord) {
                let (wh, f) = split_start_deviation(*o * s);
                any_whole |= wh != math::ZERO;
                whole.set_coord(coord, Some(wh / s));
                fraction.set_coord(coord, Some(f));
            }
        });
        redirected += any_whole as usize;
        src -= whole;
        let (dir, len) = (dest - src)
            .map_values(|_, d| (!d.is_negligible()).then_some(d))
            .decompose_normal();
        let start_offset = dir.map_values(|coord, d| {
            let f = fraction.get_coord(coord)?;
            Some(if d < math::ZERO { -f } else { f })
        });
        let (v_in, v_out) = speeds(si);
        let p = profile(len, v_in, v_out, c);
        let mut enable = CoordSel::empty();
        let mut dir_fwd = CoordSel::empty();
        dir.foreach_values(|coord, d| {
            enable.set(coord, !d.is_negligible());
            dir_fwd.set(coord, d.is_defined_positive());
        });
        let mut interp = MicroSegmentInterpolator::new_with_start_offset(
            dir.with_coord(enable.complement(), None).abs(),
            len,
            spu.with_coord(enable.complement(), None),
            start_offset,
        );
        execute_segment(&mut interp, &p, period_us, enable, dir_fwd, &mut tick, |i, t| ticks[i].push(t));
        real_pos = motor_position.advance_along(&interp.advanced_steps(), &dir);
    }
    Run { ticks, redirected }
}

/// The ideal step times (µs) of an axis along a polyline run at a constant speed `v`: when its
/// exact position crosses a half step (any direction)
fn ideal_crossings(points: &[(f64, f64)], axis: usize, v: f64) -> Vec<f64> {
    let coord = |p: &(f64, f64)| if axis == 0 { p.0 } else { p.1 };
    let mut out = Vec::new();
    let mut t0 = 0.0f64;
    for w in points.windows(2) {
        let len = ((w[1].0 - w[0].0).powi(2) + (w[1].1 - w[0].1).powi(2)).sqrt();
        let (a, b) = (coord(&w[0]) * SPM, coord(&w[1]) * SPM);
        let dur = len / v * 1e6;
        if (b - a).abs() > 1e-12 {
            // The half steps k + ½ crossed in (a, b], in the order of the motion
            let (lo, hi) = if b > a { (a, b) } else { (b, a) };
            let mut ks: Vec<f64> = Vec::new();
            let mut k = (lo - 0.5).floor() + 0.5;
            while k <= hi {
                if k > lo {
                    ks.push(k);
                }
                k += 1.0;
            }
            if b < a {
                ks.reverse();
            }
            out.extend(ks.into_iter().map(|x| t0 + (x - a) / (b - a) * dur));
        }
        t0 += dur;
    }
    out
}

/// The largest jump of the timing error between consecutive steps of each axis (µs), and the
/// largest excess of a jump over [MAX_REGULAR_JUMP_US] relative to its ideal step interval. The
/// step counts must match the ideal ones
fn timing_jumps(ticks: &[Vec<u64>; 2], ideal: &[Vec<f64>; 2]) -> (f64, f64) {
    let (mut abs_max, mut rel_max) = (0.0f64, 0.0f64);
    for axis in 0..2 {
        assert_eq!(ticks[axis].len(), ideal[axis].len(), "step count of axis {axis}");
        let err = |k: usize| (ticks[axis][k] * TICK_US as u64) as f64 - ideal[axis][k];
        for k in 1..ticks[axis].len() {
            let jump = (err(k) - err(k - 1)).abs();
            abs_max = abs_max.max(jump);
            let excess = (jump - MAX_REGULAR_JUMP_US).max(0.0);
            rel_max = rel_max.max(excess / (ideal[axis][k] - ideal[axis][k - 1]));
        }
    }
    (abs_max, rel_max)
}

/// A circle as G-code writes it: centre (100, 100), chords of about `chord` mm, coordinates with
/// 3 decimals
fn gcode_circle(r: f64, chord: f64) -> Vec<(f64, f64)> {
    let n = (2.0 * core::f64::consts::PI * r / chord).round() as usize;
    let r3 = |x: f64| (x * 1000.0).round() / 1000.0;
    let mut pts = vec![(100.0 + r, 100.0)];
    for i in 1..=n {
        let a = 2.0 * core::f64::consts::PI * i as f64 / n as f64;
        pts.push((100.0 + r3(r * a.cos()), 100.0 + r3(r * a.sin())));
    }
    pts
}

/// Runs `points` at a constant speed `v` and checks the step train against the ideal one
fn check_cruise(name: &str, points: &[(f64, f64)], v: f64) {
    let run = run_like_the_stepper(points, |_| (v, v), &constraints(v, 9800.0, 500000.0), PERIOD_US);
    let ideal = [ideal_crossings(points, 0, v), ideal_crossings(points, 1, v)];
    let (jump, _) = timing_jumps(&run.ticks, &ideal);
    // The symptom (what a logic analyzer shows), then its cause
    assert!(
        jump <= MAX_REGULAR_JUMP_US,
        "{name}: the step train jumps {jump:.0} us between two steps (max {MAX_REGULAR_JUMP_US})"
    );
    assert_eq!(run.redirected, 0, "{name}: segments redirected by a whole step");
}

//#region "split_start_deviation"

#[test]
fn a_deviation_up_to_one_step_is_all_start_offset() {
    // The rounding noise around a half step (the cause of the step train jumps) included
    for o in [0.0f32, 0.3, -0.3, 0.5, -0.5, 0.5001, -0.5001, 0.75, -0.75, 1.0, -1.0] {
        let (whole, fraction) = split_start_deviation(Real::from_f32(o));
        assert_eq!(whole, math::ZERO, "offset {o}");
        assert_eq!(fraction, Real::from_f32(o), "offset {o}");
    }
}

#[test]
fn a_deviation_beyond_one_step_redirects_by_whole_steps() {
    for (o, w) in [(1.4f32, 1.0f32), (-1.4, -1.0), (1.6, 2.0), (-1.6, -2.0), (7.2, 7.0)] {
        let (whole, fraction) = split_start_deviation(Real::from_f32(o));
        assert_eq!(whole, Real::from_f32(w), "offset {o}");
        assert!((whole + fraction - Real::from_f32(o)).abs() < Real::from_f32(1e-6), "offset {o}");
        assert!(fraction.abs() <= math::HALF, "offset {o}");
    }
}

//#endregion

//#region "Start offset beyond half a step"

/// The X step ticks of a 2 mm cruise along X at 50 mm/s (200 us per step) from `start_offset`
fn x_cruise_ticks(start_offset: f32) -> Vec<u64> {
    let c = constraints(50.0, 3000.0, 50000.0);
    let len = real(2.0);
    let p = profile(len, 50.0, 50.0, &c);
    let mut offset = TVector::new();
    offset.set_coord(CoordSel::X, Some(Real::from_f32(start_offset)));
    let dir = TVector::new().with_coord(CoordSel::X, Some(math::ONE));
    let spu = TVector::new().with_coord(CoordSel::X, Some(real(SPM)));
    let mut interp = MicroSegmentInterpolator::new_with_start_offset(dir, len, spu, offset);
    let (mut tick, mut out) = (0u64, Vec::new());
    execute_segment(&mut interp, &p, PERIOD_US, CoordSel::X, CoordSel::X, &mut tick, |_, t| out.push(t));
    out
}

#[test]
fn a_crossing_left_behind_by_the_previous_segment_is_stepped_at_once() {
    // The ideal start is a hair beyond the half step the motors did not take: that step is due
    // now, the next ones follow at the step period (20 ticks)
    let ticks = x_cruise_ticks(0.5 + 1e-3);
    assert_eq!(ticks.len(), 201);
    assert_eq!(ticks[0], 1);
    for k in 1..ticks.len() {
        let interval = ticks[k] - ticks[k - 1];
        assert!((19..=21).contains(&interval), "step {k}: interval {interval} ticks");
    }
}

#[test]
fn a_step_taken_ahead_by_the_previous_segment_is_not_repeated() {
    // The motors took the half step a hair before the ideal start: the next step is one period
    // later, not at once
    let ticks = x_cruise_ticks(-0.5 - 1e-3);
    // The ideal end is 199.499 steps ahead of the motors: 199 crossings
    assert_eq!(ticks.len(), 199);
    assert!((19..=21).contains(&ticks[0]), "first step at tick {}", ticks[0]);
    for k in 1..ticks.len() {
        let interval = ticks[k] - ticks[k - 1];
        assert!((19..=21).contains(&interval), "step {k}: interval {interval} ticks");
    }
}

//#endregion

//#region "Step train regularity"

#[test]
fn the_step_train_is_regular_across_the_windows_of_a_cruise() {
    // 50 mm along (0.6, 0.8) at 100 mm/s: only window boundaries
    check_cruise("straight cruise", &[(100.0, 100.0), (130.0, 140.0)], 100.0);
}

#[test]
fn the_step_train_is_regular_across_segment_ends_on_half_steps() {
    // Regression (logic analyzer, MKS Robin Nano): collinear X pieces of 0.505 mm (50.5 steps)
    // end on a half step every other piece
    let pts: Vec<(f64, f64)> = (0..=200).map(|i| (100.0 + 0.505 * i as f64, 100.0)).collect();
    check_cruise("collinear half-step ends", &pts, 66.0);
    // A diagonal: both axes on half steps at once
    let pts: Vec<(f64, f64)> =
        (0..=200).map(|i| (100.0 + 0.505 * i as f64, 50.0 + 0.305 * i as f64)).collect();
    check_cruise("diagonal half-step ends", &pts, 66.0);
}

#[test]
fn the_step_train_is_regular_along_gcode_circles() {
    // Regression (logic analyzer, MKS Robin Nano): the circles of the board tests. Before the
    // fix, 9-17 segments per circle were redirected by a whole step and the train jumped a
    // whole step period (up to 2-3 times the nominal one) at them
    for (r, chord, v) in [(30.0, 0.55, 66.0), (20.0, 0.2, 82.0), (40.0, 1.0, 190.0)] {
        check_cruise(&format!("circle r{r} chord {chord} v{v}"), &gcode_circle(r, chord), v);
    }
}

/// Rest to rest along (0.6, 0.8), sampled every `period_us` with the acceleration `a` and the jerk
/// `j`: the largest jump of the timing error (µs) and its excess over the tick quantization
/// relative to the step interval
fn rest_to_rest_jumps_with(period_us: u64, a: f64, j: f64) -> (f64, f64) {
    let c = constraints(200.0, a, j);
    let (start, end) = ((100.0, 100.0), (160.0, 180.0));
    let run = run_like_the_stepper(&[start, end], |_| (0.0, 0.0), &c, period_us);
    // The ideal crossings along the profile itself
    let len = (end.0 - start.0).hypot(end.1 - start.1);
    let p = profile(real(len), 0.0, 0.0, &c);
    let time_at = |s: f64| {
        let (mut lo, mut hi) = (0.0f64, p.end_time().to_f64());
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if p.eval_position(real(mid)).to_f64() < s {
                lo = mid
            } else {
                hi = mid
            }
        }
        0.5 * (lo + hi) * 1e6
    };
    let ideal = [0usize, 1].map(|axis| {
        let (a, b) = if axis == 0 { (start.0, end.0) } else { (start.1, end.1) };
        let steps = ((b - a) * SPM).round() as usize;
        (1..=steps)
            .map(|k| time_at((k as f64 - 0.5) / ((b - a) * SPM) * len))
            .collect::<Vec<f64>>()
    });
    timing_jumps(&run.ticks, &ideal)
}

#[test]
fn the_step_train_from_rest_follows_the_profile() {
    // The second-order DDA follows the start of an S-curve (v ∝ t²) with a linear rate per window.
    // When the jerk phase is not much longer than a window the first steps drift: at 100 Hz (the
    // former default) they were off by 1-4% of a step period with 3000 mm/s² / 50000 mm/s³, 39%
    // with 1250 / 40000 (an FDM profile) and 191% with 9800 / 500000. At 500 Hz (MKS) and 250 Hz,
    // within the tick quantization (the SKR, CPU bound, samples at 125 Hz: at most 0.75% with its
    // 80 steps/mm and 20 µs tick)
    for (hz, a, j) in [
        (500u64, 3000.0, 50000.0),
        (500, 9800.0, 19600.0),
        (500, 1250.0, 40000.0),
        (500, 9800.0, 500000.0),
        (250, 3000.0, 50000.0),
        (250, 9800.0, 19600.0),
        (250, 1250.0, 40000.0),
    ] {
        let (jump, rel) = rest_to_rest_jumps_with(1_000_000 / hz, a, j);
        assert!(
            rel <= 0.005,
            "{hz} Hz, {a} mm/s², {j} mm/s³: the step train jumps {:.1}% of a step period beyond the quantization ({jump:.0} us)",
            rel * 100.0
        );
    }
}

//#endregion
