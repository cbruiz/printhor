//! A composition of controllers to 'drive' motion logic
use crate::hwa;
#[allow(unused)]
use core::ops::Neg;
use hwa::Contract;
#[allow(unused)]
use hwa::HwiContract;
#[allow(unused)]
#[cfg(feature = "with-probe")]
use hwa::controllers::ProbeTrait;
use hwa::math;
#[allow(unused_imports)]
use math::ArithmeticOps;
#[allow(unused_imports)]
use math::{CoordSel, Real, TVector};

// The Z probing (`sample_z`)
#[cfg(all(feature = "with-probe", feature = "with-homing", feature = "with-z-axis"))]
use hwa::controllers::{PROBE_SETTLE_US, PROBE_SW_MODE_SETTLE_US};

// ── Homing configuration (world units, mm), as Marlin's. Overridable at build time ─────────

/// Z raise before homing X and Y (Marlin `Z_HOMING_HEIGHT`)
#[const_env::env_item("HOMING_Z_RAISE_MM")]
const HOMING_Z_RAISE_MM: f32 = 10.0;

/// Z raise before deploying the probe to take the Z sample (Marlin `Z_CLEARANCE_DEPLOY_PROBE`)
#[const_env::env_item("PROBE_DEPLOY_CLEARANCE_MM")]
const PROBE_DEPLOY_CLEARANCE_MM: f32 = 10.0;

/// Minimum Z travel searching the bed during the homing (the machine Z size if larger)
#[cfg(feature = "with-z-axis")]
#[const_env::env_item("HOMING_Z_MAX_TRAVEL_MM")]
#[cfg_attr(not(feature = "with-homing"), allow(dead_code))]
const HOMING_Z_MAX_TRAVEL_MM: f32 = 100.0;

/// Back-off before the slow approach of X and Y (Marlin `HOMING_BUMP_MM`)
#[const_env::env_item("HOMING_XY_BUMP_MM")]
#[cfg_attr(not(all(feature = "with-homing", any(feature = "with-x-axis", feature = "with-y-axis"))), allow(dead_code))]
const HOMING_XY_BUMP_MM: f32 = 5.0;

/// Back-off before the slow (fine) Z approach (Marlin `Z_HOME_BUMP_MM`)
#[cfg(feature = "with-z-axis")]
#[const_env::env_item("HOMING_Z_BUMP_MM")]
#[cfg_attr(not(feature = "with-homing"), allow(dead_code))]
const HOMING_Z_BUMP_MM: f32 = 2.0;

/// Height the homing leaves Z above the plane where the Z end-stop (or the probe) triggered
/// (Marlin `Z_AFTER_HOMING`)
#[const_env::env_item("Z_AFTER_HOMING_MM")]
const Z_AFTER_HOMING_MM: f32 = 10.0;

/// Speed divisor of the back-off and the slow (fine) approach of X and Y, from their homing feed
/// rate (Marlin `HOMING_BUMP_DIVISOR`, 2 by default there). Only with a homing feed rate
/// ([HwiContract::HOMING_FEED_RATE_PS]). 4: the homing moves have no acceleration ramp, so their
/// speed is also the velocity jump at their start and at the trigger (12.75 mm/s on the SKR Mini E3,
/// near Marlin's classic jerk, instead of 25.5 mm/s). A slower touch also repeats better
#[cfg(any(feature = "with-x-axis", feature = "with-y-axis"))]
#[cfg_attr(not(feature = "with-homing"), allow(dead_code))]
const HOMING_BUMP_DIVISOR_XY: f32 = 4.0;

/// Speed divisor of the slow (fine) approach of Z, from its homing feed rate (Marlin
/// `HOMING_BUMP_DIVISOR`). Only with a homing feed rate ([HwiContract::HOMING_FEED_RATE_PS])
#[cfg(feature = "with-z-axis")]
#[cfg_attr(not(feature = "with-homing"), allow(dead_code))]
const HOMING_BUMP_DIVISOR_Z: f32 = 4.0;

/// Step rates (steps/s) of the homing moves when the axes have no homing feed rate
/// ([HwiContract::HOMING_FEED_RATE_PS]): fast approach and travel, and slow approaches (divided
/// as the feed rates: `HOMING_BUMP_DIVISOR_XY` and `_Z`)
#[cfg_attr(
    not(all(
        feature = "with-homing",
        any(feature = "with-x-axis", feature = "with-y-axis", feature = "with-z-axis")
    )),
    allow(dead_code)
)]
const HOMING_FAST_STEP_FREQUENCY: u64 = 2000;
#[cfg_attr(not(all(feature = "with-homing", any(feature = "with-x-axis", feature = "with-y-axis"))), allow(dead_code))]
const HOMING_SLOW_XY_STEP_FREQUENCY: u64 = 500;
#[cfg(feature = "with-z-axis")]
#[cfg_attr(not(feature = "with-homing"), allow(dead_code))]
const HOMING_FAST_Z_STEP_FREQUENCY: u64 = 1000;
/// Marlin's `HOMING_BUMP_DIVISOR` of Z (4)
#[cfg(feature = "with-z-axis")]
#[cfg_attr(not(feature = "with-homing"), allow(dead_code))]
const HOMING_SLOW_Z_STEP_FREQUENCY: u64 = 250;

/// Height (world units) the homing leaves Z above the plane where the Z end-stop (or the probe)
/// triggered (see `Z_AFTER_HOMING_MM`)
pub fn homing_z_clearance() -> Real {
    Real::from_f32(Z_AFTER_HOMING_MM)
}

/// Z raise (world units) before homing X and Y (see `HOMING_Z_RAISE_MM`): above the bed when the
/// Z position is known
pub fn homing_z_raise() -> Real {
    Real::from_f32(HOMING_Z_RAISE_MM)
}

/// Z raise (world units) before deploying the probe (see `PROBE_DEPLOY_CLEARANCE_MM`)
pub fn probe_deploy_clearance() -> Real {
    Real::from_f32(PROBE_DEPLOY_CLEARANCE_MM)
}

/// Slack (world units) of the reach check of a point to probe (Marlin's `fslop`): a point
/// computed at the edge of the reach (the bed mesh, `G29`) lands a rounding error past it
#[cfg(all(feature = "with-probe", feature = "with-z-axis"))]
const PROBE_REACH_SLOP_WU: Real = hwa::make_real!(0.001);

/// Whether the nozzle can go to `nozzle` (logical, world units) to probe: within the travel
/// `low`..`high` (an axis without a bound is not limited) up to [PROBE_REACH_SLOP_WU]
#[cfg(all(feature = "with-probe", feature = "with-z-axis"))]
pub fn probe_reaches(nozzle: Real, low: Option<Real>, high: Option<Real>) -> bool {
    low.is_none_or(|low| nozzle >= low - PROBE_REACH_SLOP_WU)
        && high.is_none_or(|high| nozzle <= high + PROBE_REACH_SLOP_WU)
}

/// Speed (world units/s) of the Z raises of the probing (`G30`), the one the homing raises Z at
/// (Marlin's `Z_PROBE_FEEDRATE_FAST`, its Z homing feed rate): the Z homing feed rate
/// ([HwiContract::HOMING_FEED_RATE_PS]), or the fast homing step rate without one. Not the max
/// Z speed: a probing raise is not a print move (and a fast raise may lose steps, which would
/// corrupt the probed height)
#[cfg(all(feature = "with-probe", feature = "with-z-axis"))]
pub fn z_probe_speed(steps_per_world_unit: &TVector<Real>) -> Real {
    let up = TVector::new().with_coord(CoordSel::Z, Some(math::ONE));
    let steps_per_s = MotionDriver::homing_rate(&up, steps_per_world_unit, 1.0, HOMING_FAST_STEP_FREQUENCY);
    let spm = steps_per_world_unit
        .z
        .filter(|spm| spm.is_defined_positive())
        .unwrap_or(math::ONE);
    Real::from_lit(steps_per_s as i64, 0) / spm
}

/// Why a Z sample (homing, single probe `G30`) failed
#[cfg(feature = "with-z-axis")]
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ProbeError {
    /// The probe did not trigger within the allowed descent (a safeguard: probe failure, or no
    /// bed below)
    NotTriggered,
    /// Interrupted on purpose (`M410`/`M112`)
    Aborted,
}

/// The axes homed one after the other, in this order, before Z (see
/// [MotionDriver::homing_action])
#[cfg(all(feature = "with-homing", any(feature = "with-x-axis", feature = "with-y-axis")))]
const HOMING_XY_AXES: &[CoordSel] = &[
    #[cfg(feature = "with-x-axis")]
    CoordSel::X,
    #[cfg(feature = "with-y-axis")]
    CoordSel::Y,
];

/// The three moves of a double touch (see [MotionDriver::double_touch])
#[cfg(all(feature = "with-homing", any(feature = "with-x-axis", feature = "with-y-axis", feature = "with-z-axis")))]
struct Touch {
    /// The direction (world) of the approaches (the back-off goes the opposite way)
    toward: TVector<Real>,
    /// The longest approach (world units): the end-stop is expected before
    travel: Real,
    /// The back-off (world units)
    bump: Real,
    /// The step rates of the approach, the back-off and the slow approach
    rates: [u64; 3],
}

/// The end-stop (or the probe) a double touch finds (see [MotionDriver::double_touch]): a few
/// bytes, so that the caller does not keep a [Touch] (along the moves, in RAM)
#[cfg(all(feature = "with-homing", any(feature = "with-x-axis", feature = "with-y-axis", feature = "with-z-axis")))]
#[derive(Clone, Copy)]
enum TouchTarget {
    /// The end-stop of an X/Y axis, towards its maximum when `to_max` (else its minimum), within
    /// the travel of the axis (see [MotionDriver::axis_touch])
    #[cfg(any(feature = "with-x-axis", feature = "with-y-axis"))]
    Axis {
        coord: CoordSel,
        travel: Real,
        to_max: bool,
    },
    /// The Z end-stop (or the probe), within `max_travel` below (see [MotionDriver::z_touch])
    #[cfg(feature = "with-z-axis")]
    Z { max_travel: Real },
}

pub struct MotionDriver {
    #[cfg(feature = "with-motion")]
    pub step_actuator: hwa::controllers::StepActuatorController,
    #[cfg(feature = "with-trinamic")]
    pub trinamic_controller: hwa::controllers::TrinamicController,
    #[cfg(feature = "with-probe")]
    pub probe_controller: hwa::types::ProbeController,
    #[cfg(feature = "with-fan-layer")]
    pub fan_layer_controller: hwa::types::FanLayerController,
    #[cfg(feature = "with-fan-extra-1")]
    pub fan_extra_1_controller: hwa::types::FanExtra1Controller,
    #[cfg(feature = "with-laser-or-spindle")]
    pub _laser_controller: hwa::types::LaserController,
    #[cfg(feature = "with-coolant")]
    pub coolant_controller: hwa::types::CoolantController,
}

#[cfg(feature = "with-motion")]
impl MotionDriver {
    pub fn new(
        step_actuator: hwa::controllers::StepActuatorController,
        #[cfg(feature = "with-trinamic")] trinamic_controller: hwa::controllers::TrinamicController,
        #[cfg(feature = "with-probe")] probe_controller: hwa::types::ProbeController,
        #[cfg(feature = "with-fan-layer")] fan_layer_controller: hwa::types::FanLayerController,
        #[cfg(feature = "with-fan-extra-1")]
        fan_extra_1_controller: hwa::types::FanExtra1Controller,
        #[cfg(feature = "with-laser-or-spindle")] _laser_controller: hwa::types::LaserController,
        #[cfg(feature = "with-coolant")] coolant_controller: hwa::types::CoolantController,
    ) -> Self {
        Self {
            step_actuator,
            #[cfg(feature = "with-trinamic")]
            trinamic_controller,
            #[cfg(feature = "with-probe")]
            probe_controller,
            #[cfg(feature = "with-fan-layer")]
            fan_layer_controller,
            #[cfg(feature = "with-fan-extra-1")]
            fan_extra_1_controller,
            #[cfg(feature = "with-laser-or-spindle")]
            _laser_controller,
            #[cfg(feature = "with-coolant")]
            coolant_controller,
        }
    }

    pub fn step_actuator(&self) -> &hwa::controllers::StepActuatorController {
        &self.step_actuator
    }

    /// Homing (`G28`), as Marlin with `Z_SAFE_HOMING` (and the probe as Z end-stop). The full
    /// homing:
    ///
    /// 1. Z is raised `HOMING_Z_RAISE_MM` (the position is still unknown: relative, no end-stop).
    /// 2. X, then Y: fast approach to the end-stop, back-off `HOMING_XY_BUMP_MM` and slow approach
    ///    (both at the slow rate, see [Self::axis_touch]), towards the minimum of the axis or, for
    ///    the axes of [HwiContract::HOMING_TO_MAX], towards its maximum. The end-stops are world
    ///    (head) axes, also on Core-XY: only the one of the axis homed is watched, and when it
    ///    triggers every motor stops at once.
    /// 3. X and Y move together (straight line) to the safe homing point: the bed center minus the
    ///    probe XY offset, so that the *probe* is over the center (see
    ///    [hwa::controllers::MotionConfig::get_native_safe_homing_point]).
    /// 4. Z sample (see [Self::sample_z]): raise `PROBE_DEPLOY_CLEARANCE_MM`, deploy the probe,
    ///    fast descent until it triggers, back-off and slow (fine) approach, stow the probe and
    ///    raise `Z_AFTER_HOMING_MM`. There, the nozzle is `-probe_offset.z` above the bed plane,
    ///    plus the raise.
    ///
    /// The homing of some axes ([hwa::controllers::HomingPlan], Marlin's `G28 X Y`...) does the
    /// same steps for the given axes only: Z is raised (to `HOMING_Z_RAISE_MM` above the bed when
    /// its position is known, never lower), the given X/Y axes are homed and left at their
    /// end-stops, and only when Z is given, X and Y go to the safe homing point to sample it.
    ///
    /// The park of X and Y at the minimum of their travel afterwards is not done here: it is a
    /// planned move at the travel speed, queued behind the homing ([hwa::controllers::HomingPlan::park]).
    ///
    /// Returns the native (machine) position reached (its known coordinates), or the displacement
    /// done when it failed.
    #[cfg(feature = "with-homing")]
    pub async fn homing_action(
        &mut self,
        motion_config: &hwa::controllers::MotionConfig,
        plan: &hwa::controllers::HomingPlan,
    ) -> Result<TVector<Real>, TVector<Real>> {
        #[cfg(feature = "trace-commands")]
        hwa::info!("[trace-commands] [Homing] {:?}", plan);

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-motion-broadcast")] {
                // Best effort: the broadcast consumers only lose the reset marker
                if self.step_actuator.broadcast_channel.try_send(hwa::MotionBroadcastEvent::Reset).is_err() {
                    hwa::warn!("[Homing] Motion broadcast full: Reset event dropped");
                }
            }
        }

        #[allow(unused_mut)]
        let mut displacement = TVector::zero();
        #[allow(unused_mut)]
        let mut homing_ok = true;

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-e-axis")] {
                let _steps_per_world_unit = motion_config
                    .get_steps_per_space_unit_as_vector()
                    .with_coord(CoordSel::E, None);
            }
            else {
                let _steps_per_world_unit = motion_config.get_steps_per_space_unit_as_vector();
            }
        }
        let _machine_bounds = motion_config.get_machine_bounds();
        #[allow(unused)]
        let target = plan.end;
        // Where the X/Y homed are left: their end-stops
        #[allow(unused)]
        let endstops = motion_config.get_native_endstop_position();
        #[allow(unused_mut)]
        let mut target = target;

        // 1. Raise Z before homing X and Y: relative when its position is unknown, otherwise up
        // to the clearance (never lower)
        #[cfg(feature = "with-z-axis")]
        {
            #[cfg(feature = "trace-commands")]
            hwa::info!("[trace-commands] [Homing] Raise Z");
            let up = TVector::new().with_coord(CoordSel::Z, Some(math::ONE));
            let raise = match (plan.z_clearance, plan.start.z) {
                (Some(clearance), Some(z)) => (clearance - z).max(math::ZERO),
                _ => homing_z_raise(),
            };
            homing_ok &= self
                .shabbily_move_to(
                    up,
                    raise,
                    _steps_per_world_unit,
                    Self::homing_rate(&up, &_steps_per_world_unit, 1.0, HOMING_FAST_STEP_FREQUENCY),
                    false,
                    Some(&mut displacement),
                )
                .await;
        }

        // 2. X, then Y
        #[cfg(any(feature = "with-x-axis", feature = "with-y-axis"))]
        for coord in HOMING_XY_AXES.iter().copied() {
            if homing_ok && plan.axes.contains(coord) {
                let target = TouchTarget::Axis {
                    coord,
                    travel: _machine_bounds.get_coord(coord).unwrap_or(math::ZERO),
                    to_max: hwa::controllers::HomingPlan::homed_to_max().contains(coord),
                };
                homing_ok &= self.double_touch(target, _steps_per_world_unit, None).await;
            }
        }

        #[cfg(feature = "with-z-axis")]
        if homing_ok && plan.axes.contains(CoordSel::Z) {
            // 3. X and Y together to the safe homing point (where the plan ends them): from their
            // end-stops when just homed, or from where they are (known: see
            // `MotionPlanner::plan_homing`)
            #[cfg(any(feature = "with-x-axis", feature = "with-y-axis"))]
            {
                #[cfg(feature = "trace-commands")]
                hwa::info!("[trace-commands] [Homing] To the safe homing point");
                let mut from = plan.start;
                for coord in CoordSel::xy().iter() {
                    if plan.axes.contains(coord) {
                        from.set_coord(coord, endstops.get_coord(coord));
                    }
                }
                let (ok, reached) = self.homing_xy_move(&from, &target, _steps_per_world_unit).await;
                homing_ok &= ok;
                for coord in CoordSel::xy().iter() {
                    if let (Some(_), Some(v)) = (target.get_coord(coord), reached.get_coord(coord)) {
                        target.set_coord(coord, Some(v));
                    }
                }
            }
            // 4. Z sample (probe or end-stop), with the fine approach, and the raise after it
            if homing_ok {
                let max_travel = Real::from_f32(HOMING_Z_MAX_TRAVEL_MM)
                    .max(_machine_bounds.z.unwrap_or(math::ZERO)
                        + Real::from_f32(HOMING_Z_RAISE_MM + PROBE_DEPLOY_CLEARANCE_MM));
                #[cfg(feature = "trace-commands")]
                hwa::info!("[trace-commands] [Homing] Z sample (max travel {:?})", max_travel);
                // With the probe, raised before deploying it
                let raise = match cfg!(feature = "with-probe") {
                    true => probe_deploy_clearance(),
                    false => math::ZERO,
                };
                homing_ok &= self
                    .sample_z(raise, max_travel, _steps_per_world_unit)
                    .await
                    .is_ok();
            }
        }

        if homing_ok {
            #[cfg(feature = "trace-commands")]
            hwa::info!("[trace-commands] [Homing] Done at native {:?}", target);
            Ok(target)
        } else {
            hwa::error!("[Homing] End-stop not triggered within the axis travel");
            Err(displacement)
        }
    }

    /// The double touch that homes one axis towards its minimum, or its maximum when `to_max` (as
    /// Marlin with `X_HOME_DIR`/`Y_HOME_DIR`): fast approach to the end-stop within the axis
    /// travel, back-off `HOMING_XY_BUMP_MM` and slow approach (see [Self::double_touch]).
    ///
    /// The directions are world (head) directions, translated to motors by
    /// [Self::shabbily_move_to]: on Core-XY, homing X moves both motors the same way (A and B)
    /// and homing Y moves them opposite (A one way, B the other).
    ///
    /// Unlike Marlin, the back-off is at the slow rate (`HOMING_BUMP_DIVISOR_XY`), not at the
    /// homing feed rate: these moves have no acceleration ramp, so at the fast rate the motor
    /// reversed at once from the stop at the trigger (0 → 51 → 0 mm/s within 0.1 s on the SKR)
    #[cfg(all(feature = "with-homing", any(feature = "with-x-axis", feature = "with-y-axis")))]
    fn axis_touch(
        coord: CoordSel,
        travel: Real,
        to_max: bool,
        steps_per_world_unit: &TVector<Real>,
    ) -> Touch {
        let bump = Real::from_f32(HOMING_XY_BUMP_MM);
        #[cfg(feature = "trace-commands")]
        hwa::info!("[trace-commands] [Homing] {:?} (travel {:?}, to max: {})", coord, travel, to_max);
        let sign = match to_max {
            true => math::ONE,
            false => math::ONE.neg(),
        };
        let toward = TVector::new().with_coord(coord, Some(sign));
        let fast = Self::homing_rate(&toward, steps_per_world_unit, 1.0, HOMING_FAST_STEP_FREQUENCY);
        let slow = Self::homing_rate(&toward, steps_per_world_unit, HOMING_BUMP_DIVISOR_XY, HOMING_SLOW_XY_STEP_FREQUENCY);
        Touch {
            toward,
            travel: travel + bump,
            bump,
            rates: [fast, slow, slow],
        }
    }

    /// The double touch of the Z sample (the fine approach, as Marlin's): fast descent of at most
    /// `max_travel` until the Z end-stop (or the probe) triggers, back-off `HOMING_Z_BUMP_MM` and
    /// slow descent (see [Self::double_touch])
    #[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
    fn z_touch(max_travel: Real, steps_per_world_unit: &TVector<Real>) -> Touch {
        let down = TVector::new().with_coord(CoordSel::Z, Some(math::ONE.neg()));
        let up = TVector::new().with_coord(CoordSel::Z, Some(math::ONE));
        let descent = Self::homing_rate(&down, steps_per_world_unit, 1.0, HOMING_FAST_Z_STEP_FREQUENCY);
        let back_off = Self::homing_rate(&up, steps_per_world_unit, 1.0, HOMING_FAST_STEP_FREQUENCY);
        let slow = Self::homing_rate(&down, steps_per_world_unit, HOMING_BUMP_DIVISOR_Z, HOMING_SLOW_Z_STEP_FREQUENCY);
        Touch {
            toward: down,
            travel: max_travel,
            bump: Real::from_f32(HOMING_Z_BUMP_MM),
            rates: [descent, back_off, slow],
        }
    }

    /// The double touch of an end-stop (or the probe) `target`, as Marlin's: approach along
    /// [Touch::toward] of at most [Touch::travel] until it triggers, back-off [Touch::bump] the
    /// opposite way and slow approach (at most twice the back-off), at the step rates
    /// [Touch::rates] (in that order).
    /// `displacement` accumulates the displacement (world units). `false` when it did not trigger
    /// (or the motion was aborted): the moves after the failed one are not done.
    ///
    /// The X/Y homing and the Z sample share it: a single future (code) for the three moves of
    /// both
    #[cfg(all(feature = "with-homing", any(feature = "with-x-axis", feature = "with-y-axis", feature = "with-z-axis")))]
    async fn double_touch(
        &mut self,
        target: TouchTarget,
        steps_per_world_unit: TVector<Real>,
        mut displacement: Option<&mut TVector<Real>>,
    ) -> bool {
        let touch = match target {
            #[cfg(any(feature = "with-x-axis", feature = "with-y-axis"))]
            TouchTarget::Axis { coord, travel, to_max } => {
                Self::axis_touch(coord, travel, to_max, &steps_per_world_unit)
            }
            #[cfg(feature = "with-z-axis")]
            TouchTarget::Z { max_travel } => Self::z_touch(max_travel, &steps_per_world_unit),
        };
        // The arguments are given in place (no locals): a local kept across the await would take
        // room in the future (RAM, in the stepper task)
        for (k, &rate) in touch.rates.iter().enumerate() {
            let back_off = k == 1;
            if !self
                .shabbily_move_to(
                    match back_off {
                        true => -touch.toward,
                        false => touch.toward,
                    },
                    match k {
                        0 => touch.travel,
                        1 => touch.bump,
                        _ => touch.bump + touch.bump,
                    },
                    steps_per_world_unit,
                    rate,
                    !back_off,
                    displacement.as_deref_mut(),
                )
                .await
            {
                return false;
            }
        }
        true
    }

    /// The Z sample of the homing, also the single probe (`G30`): raises `raise` (the probe
    /// deploy clearance, `PROBE_DEPLOY_CLEARANCE_MM` in the homing), waits for the head to stand
    /// still (the motion queued before, e.g. the travel to the point) and deploys the probe, descends
    /// (fast, at most `max_travel`) until the probe (or the Z end-stop) triggers, backs off
    /// `HOMING_Z_BUMP_MM` and approaches again slowly (fine), stows the probe and raises
    /// `Z_AFTER_HOMING_MM`.
    ///
    /// Returns the descent (world units) from the deploy height to where it triggered. Nothing is
    /// raised after a failure.
    #[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
    async fn sample_z(
        &mut self,
        raise: Real,
        max_travel: Real,
        steps_per_world_unit: TVector<Real>,
    ) -> Result<Real, ProbeError> {
        use crate::tasks::task_stepper::aborted_since;
        // A stop (M410, M112) anywhere along the sample, also while its future was not polled
        let aborts = crate::tasks::task_stepper::aborts();
        let up = TVector::new().with_coord(CoordSel::Z, Some(math::ONE));
        let up_rate = Self::homing_rate(&up, &steps_per_world_unit, 1.0, HOMING_FAST_STEP_FREQUENCY);
        if raise.is_defined_positive()
            && !self
                .shabbily_move_to(up, raise, steps_per_world_unit, up_rate, false, None)
                .await
        {
            return Err(ProbeError::Aborted);
        }
        // The probe is deployed once the head stands still, ready to descend: the planned travel
        // to the point (G30, G29) is still running in the step executor when the planner is idle
        #[cfg(feature = "with-probe")]
        {
            hwa::controllers::motion_control::STEP_DRIVER.flush().await;
            if aborted_since(aborts) {
                return Err(ProbeError::Aborted);
            }
            self.probe_controller
                .lock()
                .await
                .probe_deploy_latched(PROBE_SETTLE_US, PROBE_SW_MODE_SETTLE_US)
                .await;
        }
        let mut displacement = TVector::zero();
        // Stopped while deploying: no descent (each move of the touch sees the stops from its start)
        let triggered = !aborted_since(aborts)
            && self
                .double_touch(TouchTarget::Z { max_travel }, steps_per_world_unit, Some(&mut displacement))
                .await;
        #[cfg(feature = "with-probe")]
        self.probe_controller
            .lock()
            .await
            .probe_pin_up(PROBE_SETTLE_US)
            .await;
        if aborted_since(aborts) {
            return Err(ProbeError::Aborted);
        }
        if !triggered {
            return Err(ProbeError::NotTriggered);
        }
        if !self
            .shabbily_move_to(up, homing_z_clearance(), steps_per_world_unit, up_rate, false, None)
            .await
        {
            return Err(ProbeError::Aborted);
        }
        Ok(displacement.z.unwrap_or(math::ZERO).neg())
    }

    /// Single probe (`G30`) at the current XY, as the Z sample of the homing (see
    /// [Self::sample_z]), from where Z is (the caller raised it the deploy clearance): deploys the
    /// probe, descends until it triggers (fast, then the fine approach), stows the probe and
    /// raises `Z_AFTER_HOMING_MM` (see [homing_z_clearance]) above where it triggered. When it
    /// does not trigger, Z is raised as much from the end of the descent (the probe may be
    /// pressing the bed).
    ///
    /// `max_descent` (world units) bounds the travel. Returns the descent until the trigger.
    ///
    /// The motion queue must be idle: the steps are generated here, as in the homing.
    #[cfg(all(feature = "with-probe", feature = "with-z-axis"))]
    pub async fn probe_action(
        &mut self,
        motion_config: &hwa::controllers::MotionConfig,
        max_descent: Real,
    ) -> Result<Real, ProbeError> {
        let steps_per_world_unit = motion_config.get_steps_per_space_unit_as_vector();
        let result = self
            .sample_z(math::ZERO, max_descent, steps_per_world_unit)
            .await;
        if result == Err(ProbeError::NotTriggered) {
            let up = TVector::new().with_coord(CoordSel::Z, Some(math::ONE));
            let rate = Self::homing_rate(&up, &steps_per_world_unit, 1.0, HOMING_FAST_STEP_FREQUENCY);
            let _ = self
                .shabbily_move_to(up, homing_z_clearance(), steps_per_world_unit, rate, false, None)
                .await;
        }
        result
    }

    /// Translates a direction in world coordinates to motor (space) coordinates.
    ///
    /// Identity for cartesian machines. For Core-XY, a move along X (or Y) requires both motors.
    #[cfg_attr(not(any(feature = "with-x-axis", feature = "with-y-axis", feature = "with-z-axis")), allow(dead_code))]
    #[cfg_attr(not(feature = "with-homing"), allow(dead_code))]
    fn world_to_motor_direction(vdir: &TVector<Real>) -> TVector<Real> {
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-motion-core-xy-kinematics")] {
                use hwa::HwiContract;
                let x = vdir.get_coord(CoordSel::X);
                let y = vdir.get_coord(CoordSel::Y);
                if x.is_none() && y.is_none() {
                    return *vdir;
                }
                let filled = vdir
                    .with_coord(CoordSel::X, Some(x.unwrap_or(math::ZERO)))
                    .with_coord(CoordSel::Y, Some(y.unwrap_or(math::ZERO)));
                match hwa::Contract.project_to_space(&filled) {
                    Ok(space) => space.map_values(|_, v| (!v.is_zero()).then_some(v)),
                    Err(_) => *vdir,
                }
            }
            else {
                *vdir
            }
        }
    }

    /// Translates a displacement of the motors (space coordinates, world units of belt) to the
    /// displacement of the effector in world coordinates: the inverse of
    /// [Self::world_to_motor_direction] (both are linear). Identity for cartesian machines.
    #[cfg_attr(not(any(feature = "with-x-axis", feature = "with-y-axis", feature = "with-z-axis")), allow(dead_code))]
    #[cfg_attr(not(feature = "with-homing"), allow(dead_code))]
    fn motor_to_world_displacement(displacement: &TVector<Real>) -> TVector<Real> {
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-motion-core-xy-kinematics")] {
                use hwa::HwiContract;
                let a = displacement.get_coord(CoordSel::X);
                let b = displacement.get_coord(CoordSel::Y);
                if a.is_none() && b.is_none() {
                    return *displacement;
                }
                let filled = displacement
                    .with_coord(CoordSel::X, Some(a.unwrap_or(math::ZERO)))
                    .with_coord(CoordSel::Y, Some(b.unwrap_or(math::ZERO)));
                hwa::Contract.project_to_world(&filled).unwrap_or(*displacement)
            }
            else {
                *displacement
            }
        }
    }

    /// Moves X and Y together, straight from `from` to `to` (native: the coordinates both have) at
    /// the fast homing rate, unplanned (see [Self::shabbily_move_to]). Returns whether it ended
    /// (not stopped) and the position reached: `to` (its X and Y) but for the rounding of the
    /// motors (see [Self::reached]), or `from` when there is nothing to move
    #[cfg(all(feature = "with-homing", feature = "with-z-axis", any(feature = "with-x-axis", feature = "with-y-axis")))]
    async fn homing_xy_move(
        &mut self,
        from: &TVector<Real>,
        to: &TVector<Real>,
        steps_per_world_unit: TVector<Real>,
    ) -> (bool, TVector<Real>) {
        let mut delta: TVector<Real> = TVector::new();
        for coord in CoordSel::xy().iter() {
            if let (Some(t), Some(f)) = (to.get_coord(coord), from.get_coord(coord)) {
                delta.set_coord(coord, Some(t - f));
            }
        }
        let Some(module) = delta.norm2().filter(|m| m.is_defined_positive()) else {
            return (true, *from);
        };
        #[cfg(feature = "trace-commands")]
        hwa::info!("[trace-commands] [Homing] X/Y move: {:?}", delta);
        let vdir = delta / module;
        let mut moved = delta.map_values(|_, _| Some(math::ZERO));
        let ok = self
            .shabbily_move_to(
                vdir,
                module,
                steps_per_world_unit,
                Self::homing_rate(&vdir, &steps_per_world_unit, 1.0, HOMING_FAST_STEP_FREQUENCY),
                false,
                Some(&mut moved),
            )
            .await;
        // Where the head actually is: the motors only reach whole steps (each one rounded apart:
        // on Core-XY, a diagonal move makes the X and Y reached differ from the target up to half
        // a step)
        let mut target = *from;
        for coord in CoordSel::xy().iter() {
            if delta.get_coord(coord).is_some() {
                target.set_coord(coord, to.get_coord(coord));
            }
        }
        (ok, Self::reached(&target, &delta, &moved, &steps_per_world_unit))
    }

    /// The position reached by a move from `target - delta` towards `target` that displaced the
    /// effector `moved` (world units, see [Self::shabbily_move_to]): `target` unless the steps
    /// done differ from the ones of `delta` by a fraction of a step (the rounding of each motor),
    /// in which case the coordinates are corrected by that difference
    // Used by the X/Y homing moves (with Z, `homing_xy_move`) and the tests of the Core-XY ones
    #[cfg_attr(not(all(feature = "with-homing", feature = "with-z-axis")), allow(dead_code))]
    #[cfg(any(feature = "with-x-axis", feature = "with-y-axis"))]
    fn reached(
        target: &TVector<Real>,
        delta: &TVector<Real>,
        moved: &TVector<Real>,
        steps_per_world_unit: &TVector<Real>,
    ) -> TVector<Real> {
        // Below a thousandth of a step, the difference is the float error of the conversions
        let negligible = Real::from_f32(0.001);
        let mut reached = *target;
        delta.foreach_values(|coord, d| {
            let (Some(m), Some(t)) = (moved.get_coord(coord), target.get_coord(coord)) else {
                return;
            };
            let spm = steps_per_world_unit.get_coord(coord).unwrap_or(math::ONE);
            let error = m - *d;
            if (error * spm).abs() > negligible {
                reached.set_coord(coord, Some(t + error));
            }
        });
        reached
    }

    /// The step rate (steps per second of the motor with the most steps, as
    /// [Self::shabbily_move_to] takes it) of a homing move along `vdir` (a world direction): the
    /// fastest at which no world axis of the move exceeds its homing feed rate
    /// ([HwiContract::HOMING_FEED_RATE_PS], world units/s) divided by `divisor` (1 for the fast
    /// moves, the bump divisor for the slow approach). `fallback` (steps/s) when an axis of the
    /// move has no feed rate.
    #[cfg_attr(not(any(feature = "with-x-axis", feature = "with-y-axis", feature = "with-z-axis")), allow(dead_code))]
    #[cfg_attr(not(feature = "with-homing"), allow(dead_code))]
    fn homing_rate(vdir: &TVector<Real>, steps_per_mm: &TVector<Real>, divisor: f32, fallback: u64) -> u64 {
        Self::homing_step_frequency(&Contract::HOMING_FEED_RATE_PS, vdir, steps_per_mm, Real::from_f32(divisor), fallback)
    }

    /// [Self::homing_rate] with the given homing feed rates (world units/s)
    #[cfg_attr(not(any(feature = "with-x-axis", feature = "with-y-axis", feature = "with-z-axis")), allow(dead_code))]
    #[cfg_attr(not(feature = "with-homing"), allow(dead_code))]
    fn homing_step_frequency(
        feed_rates: &TVector<Real>,
        vdir: &TVector<Real>,
        steps_per_mm: &TVector<Real>,
        divisor: Real,
        fallback: u64,
    ) -> u64 {
        // Speed along the move (world units/s), set by its most limiting axis
        let mut speed: Option<Real> = None;
        let mut every_axis_has_rate = true;
        vdir.foreach_values(|coord, v| {
            if v.is_zero() {
                return;
            }
            match feed_rates.get_coord(coord).filter(|f| f.is_defined_positive()) {
                Some(feed) => {
                    let s = feed / v.abs();
                    speed = Some(speed.map_or(s, |m| m.min(s)));
                }
                None => every_axis_has_rate = false,
            }
        });
        let speed = match speed {
            Some(s) if every_axis_has_rate && divisor.is_defined_positive() => s / divisor,
            _ => return fallback,
        };
        // Steps per world unit along the move of the motor with the most steps
        let mut major = math::ZERO;
        Self::world_to_motor_direction(vdir).foreach_values(|coord, v| {
            if let Some(spm) = steps_per_mm.get_coord(coord) {
                major = major.max((*v * spm).abs());
            }
        });
        match (speed * major).round().to_i64() {
            Some(f) if f > 0 => f as u64,
            _ => fallback,
        }
    }

    /// A move of `module` world units along `vdir` (a world direction) at `step_frequency` steps
    /// per second of the axis with the most steps, executed by the step executor (ISR) as the
    /// regular motion: a sequence of step windows (see [hwa::controllers::StepPlan::watched]).
    ///
    /// When `check_endstops`, the end-stops of the world axes of the move are checked by the ISR
    /// on every tick before stepping: the move stops at the first tick an end-stop is found
    /// triggered (latency: one tick, e.g. 20 µs at 50 kHz), whatever the load of the async tasks.
    /// `position` accumulates the displacement done by the effector (world units: on Core-XY, the
    /// steps done by the motors are translated back to X and Y). `false` when the move was
    /// aborted (M410/M112) or, checking the end-stops, none triggered within the travel.
    /// Only with the homing (the probing comes with it): they use it
    #[cfg(feature = "with-homing")]
    #[cfg_attr(not(any(feature = "with-x-axis", feature = "with-y-axis", feature = "with-z-axis")), allow(dead_code))]
    async fn shabbily_move_to(
        &mut self,
        vdir: TVector<Real>,
        module: Real,
        steps_per_mm: TVector<Real>,
        step_frequency: u64,
        check_endstops: bool,
        position: Option<&mut TVector<Real>>,
    ) -> bool {
        use crate::tasks::task_stepper::{
            STEPPER_PLANNER_CLOCK_PERIOD_US, STEPPER_PLANNER_MICROSEGMENT_PERIOD_US, aborted_since,
        };
        // A stop (M410, M112) from now on, also one that ended while this future was not polled
        let aborts = crate::tasks::task_stepper::aborts();
        use hwa::controllers::motion_control::{
            MultiTimer, STEP_DRIVER, StepPlan, pause_ticker, resume_ticker, ticker_running,
        };

        // The end-stops to check are the ones of the world axis of the move
        let mut endstop_channel = hwa::CoordSel::empty();
        vdir.foreach_values(|coord, v| endstop_channel.set(coord, !v.is_zero()));
        let endstops = match check_endstops {
            true => endstop_channel,
            false => hwa::CoordSel::empty(),
        };
        // The direction is given in world coordinates: translate it to motors
        let vdir = Self::world_to_motor_direction(&vdir);

        let steps_to_advance: TVector<u32> = (vdir * module * steps_per_mm)
            .abs()
            .round()
            .map_values(|_, v| v.to_i32().and_then(|vi| Some(vi as u32)));
        // Multi-axis moves (e.g. X and Y together) step every axis proportionally: the axis with
        // the most steps sets the pace, so all of them start and end together (straight line)
        let mut n_major: u32 = 0;
        steps_to_advance.foreach_values(|_, v| n_major = n_major.max(*v));
        let mut dir_fwd = hwa::CoordSel::empty();
        vdir.foreach_values(|coord, v| dir_fwd.set(coord, v.is_defined_positive()));

        // After the motion still queued in the step executor (e.g. the moves before a G28)
        STEP_DRIVER.flush().await;

        if n_major == 0 {
            let triggered = check_endstops && self.step_actuator().end_stop_triggered(endstops);
            return !aborted_since(aborts) && (!check_endstops || triggered);
        }

        // The ticker may be paused (steppers parked, e.g. a G30 after some idle time): it runs
        // for this move only
        let ticker_was_running = ticker_running();
        if !ticker_was_running {
            resume_ticker();
        }
        // The (all enabled) drivers and the directions of the first window are applied, whatever
        // was applied before
        STEP_DRIVER.reset();
        STEP_DRIVER.begin_watch();

        // Simulators may speed the homing moves up (the same steps and end-stop checks, faster)
        let step_frequency = (step_frequency * Contract::HOMING_STEP_FREQUENCY_SCALE).max(1);
        let total_us: u64 = (n_major as u64 * 1_000_000 / step_frequency).max(1);
        let window_us = (STEPPER_PLANNER_MICROSEGMENT_PERIOD_US as u64).max(1);
        // Steps scheduled so far, per motor
        let mut scheduled: TVector<u32> = TVector::zero();
        let mut t_us: u64 = 0;
        while t_us < total_us {
            // No more windows once an end-stop triggered (the ISR drops the queued ones)
            if STEP_DRIVER.watch_triggered() || aborted_since(aborts) {
                break;
            }
            let t_end = (t_us + window_us).min(total_us);
            let width_us = (t_end - t_us) as u32;
            let mut multi_timer = MultiTimer::new();
            multi_timer.set_displace_width(width_us);
            let mut counts: TVector<u32> = TVector::new();
            steps_to_advance.foreach_values(|coord, n| {
                // Steps due by the end of the window (rounded), as a uniform rate along the move
                let due = ((*n as u64 * t_end + total_us / 2) / total_us) as u32;
                let done = scheduled.get_coord(coord).unwrap_or(0);
                let count = due.saturating_sub(done);
                if count > 0 {
                    counts.set_coord(coord, Some(count));
                    multi_timer.set_channel_uniform(
                        coord,
                        Some(width_us / count),
                        STEPPER_PLANNER_CLOCK_PERIOD_US,
                    );
                    scheduled.set_coord(coord, Some(done + count));
                }
            });
            multi_timer.set_max_count(&counts);
            STEP_DRIVER
                .push_plan(StepPlan::watched(
                    0,
                    multi_timer,
                    hwa::CoordSel::all_axis(),
                    dir_fwd,
                    endstops,
                ))
                .await;
            t_us = t_end;
        }
        STEP_DRIVER.flush().await;
        let (endstop_triggered, steps_advanced) = STEP_DRIVER.end_watch();
        if !ticker_was_running {
            pause_ticker();
        }
        let aborted = aborted_since(aborts);
        if aborted {
            hwa::warn!("[motion_driver] Move interrupted (motion aborted)");
        }

        match position {
            Some(mut _p) => {
                // Steps advanced per motor, in the direction of each motor, as world units of belt
                let motors = vdir.sign()
                    * steps_advanced.map_values(|_, c| Some(Real::from_lit(c.into(), 0)))
                    / steps_per_mm;
                *_p += Self::motor_to_world_displacement(&motors);
            }
            None => {}
        }

        // When checking end-stops, reaching the full travel means the end-stop was not found
        !aborted && (!check_endstops || endstop_triggered)
    }
}

// Its only test needs the cartesian X, Y and Z axes
#[cfg(all(
    test,
    feature = "with-x-axis",
    feature = "with-y-axis",
    feature = "with-z-axis",
    not(feature = "with-motion-core-xy-kinematics")
))]
mod tests {
    use super::*;

    #[test]
    fn homing_step_frequency_from_feed_rates() {
        // Marlin's HOMING_FEEDRATE_MM_M (51, 51, 5 mm/s) with 80/80/400 steps/mm
        let feeds = hwa::make_vector_real!(x = 51.0, y = 51.0, z = 5.0);
        let spm = hwa::make_vector_real!(x = 80.0, y = 80.0, z = 400.0);
        let rate = |feeds: &TVector<Real>, vdir: &TVector<Real>, divisor: f32| {
            MotionDriver::homing_step_frequency(feeds, vdir, &spm, Real::from_f32(divisor), 7)
        };
        let x = TVector::new().with_coord(CoordSel::X, Some(math::ONE.neg()));
        let z = TVector::new().with_coord(CoordSel::Z, Some(math::ONE));
        // Fast approach, and the slow one (bump divisors 4 and 4): 12.75 mm/s on X/Y
        assert_eq!(rate(&feeds, &x, 1.0), 4080);
        assert_eq!(rate(&feeds, &x, HOMING_BUMP_DIVISOR_XY), 1020);
        assert_eq!(rate(&feeds, &z, 1.0), 2000);
        assert_eq!(rate(&feeds, &z, HOMING_BUMP_DIVISOR_Z), 500);
        // X and Y together: the most limiting axis (Y, 0.8 · 63.75 = 51 mm/s) sets the pace of
        // the motor with the most steps (Y, 64 steps per unit along the move)
        let diagonal = hwa::make_vector_real!(x = 0.6, y = 0.8);
        assert_eq!(rate(&feeds, &diagonal, 1.0), 4080);
        // An axis of the move without a feed rate: the fixed step rate
        assert_eq!(rate(&hwa::make_vector_real!(x = 51.0, y = 51.0), &z, 1.0), 7);
        assert_eq!(rate(&TVector::new(), &x, 1.0), 7);
    }
}

// The homing moves of a Core-XY machine: world (head) directions translated to the motors
#[cfg(all(
    test,
    feature = "with-x-axis",
    feature = "with-y-axis",
    feature = "with-z-axis",
    feature = "with-motion-core-xy-kinematics"
))]
mod core_xy_tests {
    use super::*;

    fn xy(x: f32, y: f32) -> TVector<Real> {
        TVector::new()
            .with_coord(CoordSel::X, Some(Real::from_f32(x)))
            .with_coord(CoordSel::Y, Some(Real::from_f32(y)))
    }

    /// The standard (Marlin's `CORE_XY`, Klipper's `corexy`) motors of each homing direction:
    /// A = X + Y, B = X - Y
    #[test]
    fn homing_directions_move_the_standard_motors() {
        // Towards the X end-stop (minimum): both motors backwards
        assert_eq!(MotionDriver::world_to_motor_direction(&TVector::new().with_coord(CoordSel::X, Some(math::ONE.neg()))), xy(-1.0, -1.0));
        // Towards the Y end-stop (minimum): A backwards, B forwards
        assert_eq!(MotionDriver::world_to_motor_direction(&TVector::new().with_coord(CoordSel::Y, Some(math::ONE.neg()))), xy(-1.0, 1.0));
        // Towards the maximum of Y: A forwards, B backwards
        assert_eq!(MotionDriver::world_to_motor_direction(&TVector::new().with_coord(CoordSel::Y, Some(math::ONE))), xy(1.0, -1.0));
        // Z is not translated
        let z = TVector::new().with_coord(CoordSel::Z, Some(math::ONE));
        assert_eq!(MotionDriver::world_to_motor_direction(&z), z);
    }

    /// The displacement of the motors back to the head: the inverse of the direction translation
    #[test]
    fn motor_displacement_translates_back_to_the_head() {
        // Both motors forwards: the head moves along X
        assert_eq!(MotionDriver::motor_to_world_displacement(&xy(10.0, 10.0)), xy(10.0, 0.0));
        // Opposite: along Y
        assert_eq!(MotionDriver::motor_to_world_displacement(&xy(-4.0, 4.0)), xy(0.0, -4.0));
        // A alone: the diagonal
        let a_only = TVector::new().with_coord(CoordSel::X, Some(Real::from_f32(2.0)));
        assert_eq!(MotionDriver::motor_to_world_displacement(&a_only), xy(1.0, 1.0));
        // Z alone is untouched
        let z = TVector::new().with_coord(CoordSel::Z, Some(Real::from_f32(3.0)));
        assert_eq!(MotionDriver::motor_to_world_displacement(&z), z);
    }

    /// The homing feed rates are world (head) speeds: on an axis alone each motor goes at the
    /// feed rate; in a diagonal, the motor with the most steps sets the pace
    #[test]
    fn homing_step_frequency_from_feed_rates() {
        let feeds = hwa::make_vector_real!(x = 51.0, y = 51.0, z = 5.0);
        let spm = hwa::make_vector_real!(x = 80.0, y = 80.0, z = 400.0);
        let rate = |vdir: &TVector<Real>, divisor: f32| {
            MotionDriver::homing_step_frequency(&feeds, vdir, &spm, Real::from_f32(divisor), 7)
        };
        let x = TVector::new().with_coord(CoordSel::X, Some(math::ONE.neg()));
        let y = TVector::new().with_coord(CoordSel::Y, Some(math::ONE.neg()));
        assert_eq!(rate(&x, 1.0), 4080);
        assert_eq!(rate(&y, 1.0), 4080);
        assert_eq!(rate(&y, HOMING_BUMP_DIVISOR_XY), 1020);
        // (0.6, 0.8) at 63.75 mm/s (Y limits): A = X + Y = 1.4 units of belt per unit along the
        // move, 112 steps: 7140 steps/s
        assert_eq!(rate(&xy(0.6, 0.8), 1.0), 7140);
    }

    /// The position reached is corrected only by a real difference of steps (a rounding of the
    /// motors), not by the float error of the conversions
    #[test]
    fn reached_position_follows_the_steps_done() {
        let spm = hwa::make_vector_real!(x = 80.0, y = 80.0, z = 400.0);
        let target = xy(100.0, 100.0).with_coord(CoordSel::Z, Some(Real::from_f32(10.0)));
        let delta = xy(117.3, 121.0);
        // The same displacement (but for a float error): the target
        let moved = xy(117.300_01, 121.0);
        assert_eq!(MotionDriver::reached(&target, &delta, &moved, &spm), target);
        // Half a step short in X (1/160 mm): corrected
        let moved = xy(117.3 - 1.0 / 160.0, 121.0);
        let reached = MotionDriver::reached(&target, &delta, &moved, &spm);
        let x = reached.x.unwrap().to_f64();
        assert!((x - (100.0 - 1.0 / 160.0)).abs() < 1e-4, "{:?}", reached);
        assert_eq!(reached.y, target.y);
        assert_eq!(reached.z, target.z);
    }
}
