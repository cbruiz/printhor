//! Tool actions: the output changes requested by `M106`/`M107` (fans), `M3`/`M4`/`M5` (laser or
//! spindle) and `M7`/`M8`/`M9` (coolant), queued with the motion.
//!
//! A tool action takes effect at the point of the motion queue where it was issued: right after
//! the motion queued before it, and right before the motion queued after it. It never takes a
//! slot of the motion queue: it is attached to the newest queued entry (see
//! `RingBuffer::post_tools`), so it neither shortens the look-ahead nor breaks the motion
//! chaining. When that entry has been executed, the step executor (ISR) applies the actions
//! between its last step window and the first window of the next motion (see
//! [super::motion_control::StepPlan::marker]): no time is added between both, and the switch happens within one
//! tick of the motion reaching the junction.
#[allow(unused_imports)]
use crate::hwa;

/// Laser or spindle state (`M3`/`M4`/`M5`). The power is a percentage, `[0, 100]`.
///
/// Its discriminants start at 1, as [Switch], so that `Option<CutterState>` is `None` = 0
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "with-defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum CutterState {
    /// `M5`
    Off = 1,
    /// `M3`: spindle on, clockwise. Laser on at constant power (as GRBL laser mode): off during
    /// the rapids (`G0`) and the homing, back at the programmed power with the next cutting move.
    /// Kept while stopped (a dwell burns a spot)
    Clockwise(u8) = 2,
    /// `M4`: spindle on, counter-clockwise. Laser on in dynamic power mode (as GRBL and Marlin):
    /// along the motion, the power is scaled by the speed relative to the programmed one (the
    /// `F` of each move), so that the energy per unit of length stays the same while the motion
    /// accelerates, brakes or turns a corner. Off while stopped, during the rapids (`G0`) and the
    /// homing (see [dynamic_power_thousandths])
    CounterClockwise(u8) = 3,
}

/// An on/off output state: the coolant (`M7`/`M8`/`M9`), the dynamic mode of the layer fan
/// (`M106 D`).
///
/// Instead of a `bool` because of `Option<Switch>` (`None`: unchanged): its discriminants start at
/// 1, so `None` is 0, while `Option<bool>` is `None` = 2. Every field of [ToolActions::NONE] is
/// then zero, and so is the initial state of the step executor (`STEP_DRIVER`, which holds the
/// micro-segment queue): zero-initialized in `.bss`, instead of a `.data` image as large as the
/// queue (16 KB with a queue of 128) copied from flash
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "with-defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Switch {
    Off = 1,
    On = 2,
}

impl Switch {
    pub const fn from_bool(on: bool) -> Self {
        match on {
            true => Switch::On,
            false => Switch::Off,
        }
    }

    pub const fn is_on(self) -> bool {
        matches!(self, Switch::On)
    }
}

/// The scale of the speed ratio of the step windows of a move (see [window_speed_ratio]):
/// `500 / v`, `v` the speed programmed for the move (space units/s). `None` without one (rapids,
/// homing): the tools in dynamic mode are off over its windows. Once per move
#[cfg(any(feature = "with-laser-or-spindle", feature = "with-fan-layer"))]
#[inline]
pub fn speed_ratio_scale(speed_programmed_su_s: hwa::math::Real) -> Option<hwa::math::Real> {
    match speed_programmed_su_s.is_defined_positive() {
        true => Some(hwa::math::Real::from_lit(500, 0) / speed_programmed_su_s),
        false => None,
    }
}

/// The scale of the speed ratio of the step windows for the layer fan in dynamic mode (see
/// [window_speed_ratio], [adaptive_fan_thousandths]): `500 / v`, `v` the speed at which it reaches
/// full power ([hwa::HwiContract::FAN_LAYER_FULL_POWER_SPEED_PS]). Constant: computed once
#[cfg(feature = "with-fan-layer")]
pub fn fan_speed_ratio_scale() -> Option<hwa::math::Real> {
    use hwa::HwiContract;
    speed_ratio_scale(hwa::math::Real::from_f32(hwa::Contract::FAN_LAYER_FULL_POWER_SPEED_PS))
}

/// The scale of the fan speed ratio of the windows of a move ([fan_speed_ratio_scale]) along `u`,
/// its unit vector in space. The profile speeds of the windows are of the space (the motors and the
/// extruder), the speed of the full power of the fan is of the head along its path. On a Core-XY
/// the motors A = X + Y and B = X − Y move up to √2 times as much as the head (a move along X turns
/// both by its length): the scale is multiplied by the path of the head per space unit, the length
/// of `((uA + uB) / 2, (uA − uB) / 2, uZ...)` (see `kinematics::core_xy`), once per move. On a
/// Cartesian machine the path is the space but for the extruder share (`1 − (e/l)²/2`, negligible):
/// unchanged
#[cfg(feature = "with-fan-layer")]
#[inline]
pub fn fan_segment_scale(scale: Option<hwa::math::Real>, _u: &hwa::math::TVector<hwa::math::Real>) -> Option<hwa::math::Real> {
    #[cfg(feature = "with-motion-core-xy-kinematics")]
    let scale = scale.map(|scale| {
        let mut path = _u.selecting(hwa::CoordSel::motion_relevant_axis());
        if path.x.is_some() || path.y.is_some() {
            let (a, b) = (path.x.unwrap_or(hwa::math::ZERO), path.y.unwrap_or(hwa::math::ZERO));
            path.x = Some((a + b) / hwa::math::TWO);
            path.y = Some((a - b) / hwa::math::TWO);
        }
        scale * path.norm2().unwrap_or(hwa::math::ZERO)
    });
    scale
}

/// The mean speed of a step window relative to a reference speed, in thousandths: `(v_start +
/// v_end) · scale` (`scale` from [speed_ratio_scale]; `v_start`, `v_end` the profile speed at both
/// ends of the window), saturated to the `u16` range. For the laser dynamic power the reference is
/// the speed programmed for the move, for the layer fan in dynamic mode the speed of its full
/// power (see `fan_speed_ratio_scale`). An addition, a product and a conversion per window
#[cfg(any(feature = "with-laser-or-spindle", feature = "with-fan-layer"))]
#[inline]
pub fn window_speed_ratio(scale: hwa::math::Real, v_start: hwa::math::Real, v_end: hwa::math::Real) -> u16 {
    ((v_start + v_end) * scale).int().clamp(0, u16::MAX as i64) as u16
}

/// The power (thousandths of full power) of the laser in dynamic mode (`M4` at `power` percent)
/// over a step window whose speed is `speed_ratio` thousandths of the programmed one: `power ·
/// speed_ratio`, capped at full power (the ratio exceeds 1 with an M220 speed rate above 100%). Off
/// without a programmed speed (`None`: rapids, homing, no motion)
#[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
pub const fn dynamic_power_thousandths(power: u8, speed_ratio: Option<u16>) -> u16 {
    match speed_ratio {
        None => 0,
        Some(ratio) => {
            let p = power as u32 * ratio as u32 / 100;
            if p > 1000 { 1000 } else { p as u16 }
        }
    }
}

/// The power (thousandths of full power) of the layer fan in dynamic mode at `power` percent
/// (`M106 S`), over a step window whose speed is `speed_ratio` thousandths of the speed of its
/// full power (see [fan_speed_ratio_scale]): `power` is the minimum, and the power rises linearly
/// with the speed, up to full power at that speed and above (`power + (100 - power) · ratio`).
/// So the fan never stops at a low speed (an arc, a short perimeter), and the faster the head lays
/// the plastic, the more air it gets. A ratio of zero (the windows that do not extrude, and the
/// motion stopped) keeps the minimum. Off at `power` zero (`M107`, `M106 S0`: the first layers)
#[cfg(feature = "with-fan-layer")]
#[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
pub const fn adaptive_fan_thousandths(power: u8, speed_ratio: u16) -> u16 {
    if power == 0 {
        return 0;
    }
    let min = if power > 100 { 1000 } else { power as u32 * 10 };
    let ratio = if speed_ratio > 1000 { 1000 } else { speed_ratio as u32 };
    (min + (1000 - min) * ratio / 1000) as u16
}

/// The power (thousandths of full power) of the layer fan in dynamic mode (`M106 D1`), from the
/// tool state `tools` (every action applied so far), over a step window whose speed is
/// `speed_ratio` thousandths of the speed of its full power: see [adaptive_fan_thousandths]. Off
/// while it has no power yet (`M106 D1` alone). `None` when the fan is not in dynamic mode: its
/// `M106` power applies as it is
#[cfg(feature = "with-fan-layer")]
#[inline]
pub const fn dynamic_fan_thousandths(tools: &ToolActions, speed_ratio: u16) -> Option<u16> {
    match (tools.fan_layer_dynamic, tools.fan_layer) {
        (Some(Switch::On), Some(power)) => Some(adaptive_fan_thousandths(power, speed_ratio)),
        (Some(Switch::On), None) => Some(0),
        _ => None,
    }
}

impl CutterState {
    /// The power applied, `[0, 100]`
    pub const fn power(&self) -> u8 {
        match self {
            CutterState::Off => 0,
            CutterState::Clockwise(p) | CutterState::CounterClockwise(p) => *p,
        }
    }

    /// Whether the cutter is on (with some power)
    pub const fn is_on(&self) -> bool {
        self.power() > 0
    }
}

/// The output changes requested at the same point of the motion queue. Each field is the new
/// state of an output, `None` when unchanged. Since they apply at the same instant, only the
/// last request of each output matters (see [ToolActions::merge]). [ToolActions::NONE] is all
/// zeros (see [Switch]).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "with-defmt", derive(defmt::Format))]
pub struct ToolActions {
    /// Layer fan power `[0, 100]` (`M106 P0`, `M107`)
    pub fan_layer: Option<u8>,
    /// Layer fan dynamic power (`M106 D1` on, `D0` off, see [dynamic_fan_thousandths])
    #[cfg(feature = "with-fan-layer")]
    pub fan_layer_dynamic: Option<Switch>,
    /// Extra fan power `[0, 100]` (`M106 P1`)
    pub fan_extra1: Option<u8>,
    /// Laser or spindle (`M3`, `M4`, `M5`)
    pub cutter: Option<CutterState>,
    /// Mist coolant (`M7` on, `M9` off)
    pub coolant_mist: Option<Switch>,
    /// Flood coolant (`M8` on, `M9` off)
    pub coolant_flood: Option<Switch>,
}

impl ToolActions {
    /// No change
    pub const NONE: Self = Self {
        fan_layer: None,
        #[cfg(feature = "with-fan-layer")]
        fan_layer_dynamic: None,
        fan_extra1: None,
        cutter: None,
        coolant_mist: None,
        coolant_flood: None,
    };

    /// Everything that may hurt or burn off: laser/spindle and coolant (emergency stop)
    pub const CUTTER_AND_COOLANT_OFF: Self = Self {
        fan_layer: None,
        #[cfg(feature = "with-fan-layer")]
        fan_layer_dynamic: None,
        fan_extra1: None,
        cutter: Some(CutterState::Off),
        coolant_mist: Some(Switch::Off),
        coolant_flood: Some(Switch::Off),
    };

    /// Whether nothing changes. Always inlined: the step ticker checks it at every window change
    #[inline(always)]
    pub const fn is_empty(&self) -> bool {
        #[cfg(feature = "with-fan-layer")]
        if self.fan_layer_dynamic.is_some() {
            return false;
        }
        self.fan_layer.is_none()
            && self.fan_extra1.is_none()
            && self.cutter.is_none()
            && self.coolant_mist.is_none()
            && self.coolant_flood.is_none()
    }

    /// Adds the `newer` changes, requested after these ones at the same point of the queue: per
    /// output, the newest request wins
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    pub fn merge(&mut self, newer: &ToolActions) {
        if newer.fan_layer.is_some() {
            self.fan_layer = newer.fan_layer;
        }
        #[cfg(feature = "with-fan-layer")]
        if newer.fan_layer_dynamic.is_some() {
            self.fan_layer_dynamic = newer.fan_layer_dynamic;
        }
        if newer.fan_extra1.is_some() {
            self.fan_extra1 = newer.fan_extra1;
        }
        if newer.cutter.is_some() {
            self.cutter = newer.cutter;
        }
        if newer.coolant_mist.is_some() {
            self.coolant_mist = newer.coolant_mist;
        }
        if newer.coolant_flood.is_some() {
            self.coolant_flood = newer.coolant_flood;
        }
    }

    /// The changes allowed in dry run (`M37 S1`): the motion is virtual, so the laser/spindle is
    /// never turned on (a laser on a still head burns a single spot). Turning it off is kept
    pub fn for_dry_run(mut self) -> Self {
        if self.cutter.is_some_and(|c| c.is_on()) {
            self.cutter = None;
        }
        self
    }
}

/// The coolant state after `actions`, from `state`: bit 0 mist (`M7`), bit 1 flood (`M8`); `M9`
/// clears both. The coolant output is a single one: on while either is on (any bit set)
pub const fn coolant_state(state: u8, actions: &ToolActions) -> u8 {
    const MIST: u8 = 1;
    const FLOOD: u8 = 2;
    let state = match actions.coolant_mist {
        Some(Switch::On) => state | MIST,
        Some(Switch::Off) => state & !MIST,
        None => state,
    };
    match actions.coolant_flood {
        Some(Switch::On) => state | FLOOD,
        Some(Switch::Off) => state & !FLOOD,
        None => state,
    }
}

/// The outputs the step executor drives (see `SoftTimer::setup_tools`). Each one shares the
/// PWM of its controller: the PWM mutex of a board must be a critical section one
/// (`SyncCsMutexType`) for any output listed here, as the step executor runs in the ISR.
pub struct ToolOutputs {
    #[cfg(feature = "with-fan-layer")]
    fan_layer: hwa::types::InnerFanLayerController,
    #[cfg(feature = "with-fan-extra-1")]
    fan_extra1: hwa::types::InnerFanExtra1Controller,
    #[cfg(feature = "with-laser-or-spindle")]
    laser: hwa::types::InnerLaserController,
    #[cfg(feature = "with-coolant")]
    coolant: hwa::types::InnerCoolantController,
    /// The coolant requested (see [coolant_state])
    #[cfg(feature = "with-coolant")]
    coolant_state: u8,
}

impl ToolOutputs {
    pub const fn new(
        #[cfg(feature = "with-fan-layer")] fan_layer: hwa::types::InnerFanLayerController,
        #[cfg(feature = "with-fan-extra-1")] fan_extra1: hwa::types::InnerFanExtra1Controller,
        #[cfg(feature = "with-laser-or-spindle")] laser: hwa::types::InnerLaserController,
        #[cfg(feature = "with-coolant")] coolant: hwa::types::InnerCoolantController,
    ) -> Self {
        Self {
            #[cfg(feature = "with-fan-layer")]
            fan_layer,
            #[cfg(feature = "with-fan-extra-1")]
            fan_extra1,
            #[cfg(feature = "with-laser-or-spindle")]
            laser,
            #[cfg(feature = "with-coolant")]
            coolant,
            #[cfg(feature = "with-coolant")]
            coolant_state: 0,
        }
    }

    /// Applies the changes to the outputs. Without a coolant output (`with-coolant`), `M7`/`M8`/`M9`
    /// only change the tool state (see `SoftTimer::applied_tools`)
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    pub fn apply(&mut self, _actions: &ToolActions) {
        #[cfg(feature = "with-fan-layer")]
        if let Some(power) = _actions.fan_layer {
            self.fan_layer.set_power(power);
        }
        #[cfg(feature = "with-fan-extra-1")]
        if let Some(power) = _actions.fan_extra1 {
            // The manual setting, not below what the hot-end fan needs (see `task_temperature`)
            crate::processing::FAN_EXTRA1_MANUAL_POWER
                .store(power, core::sync::atomic::Ordering::Relaxed);
            self.fan_extra1.set_power(crate::processing::fan_extra1_power(power));
        }
        #[cfg(feature = "with-laser-or-spindle")]
        if let Some(cutter) = _actions.cutter {
            match cutter {
                // Dynamic power: off until the motion sets it (see `set_laser_thousandths`)
                CutterState::CounterClockwise(_) => self.laser.set_power(0),
                _ => self.laser.set_power(cutter.power()),
            }
        }
        #[cfg(feature = "with-coolant")]
        if _actions.coolant_mist.is_some() || _actions.coolant_flood.is_some() {
            let state = coolant_state(self.coolant_state, _actions);
            if state != self.coolant_state {
                self.coolant_state = state;
                self.coolant.set_power(if state != 0 { 100 } else { 0 });
            }
        }
    }

    /// The layer fan power (thousandths of full power) along the motion in dynamic mode (`M106 D1`,
    /// see [dynamic_fan_thousandths]), set by the step executor at the start of every step window.
    /// Also its `M106` power again when the mode ends
    #[cfg(feature = "with-fan-layer")]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    pub fn set_fan_layer_thousandths(&mut self, thousandths: u16) {
        self.fan_layer.set_power_thousandths(thousandths);
    }

    /// The laser power (thousandths of full power) along the motion (`M3` rapids off, `M4` dynamic
    /// power), set by the step executor at the start of every step window
    #[allow(unused)]
    #[cfg_attr(feature = "step-isr-in-ram", unsafe(link_section = ".data.ram_func"))]
    pub fn set_laser_thousandths(&mut self, _thousandths: u16) {
        #[cfg(feature = "with-laser-or-spindle")]
        self.laser.set_power_thousandths(_thousandths);
    }
}

/// Test instrumentation of the native simulator: the tool actions applied by the step executor,
/// with the step position (see [super::step_trace]) of the motors at that instant
#[cfg(all(test, feature = "native"))]
pub mod tool_trace {
    use super::ToolActions;
    use crate::hwa::controllers::step_trace;
    use std::sync::Mutex;

    static LOG: Mutex<Option<std::vec::Vec<(ToolActions, step_trace::Steps)>>> = Mutex::new(None);

    /// Starts recording
    pub fn start() {
        *LOG.lock().unwrap() = Some(std::vec::Vec::new());
    }

    /// Stops recording and returns the actions applied since [start], in order
    pub fn stop() -> std::vec::Vec<(ToolActions, step_trace::Steps)> {
        LOG.lock().unwrap().take().unwrap_or_default()
    }

    pub(crate) fn record(actions: &ToolActions) {
        if let Some(log) = LOG.lock().unwrap().as_mut() {
            log.push((*actions, step_trace::current()));
        }
    }

    static LASER: Mutex<Option<std::vec::Vec<(u16, step_trace::Steps)>>> = Mutex::new(None);

    /// Starts recording the laser dynamic power (`M4`)
    pub fn start_laser() {
        *LASER.lock().unwrap() = Some(std::vec::Vec::new());
    }

    /// Stops recording and returns every change of the laser dynamic power (thousandths of full
    /// power) since [start_laser], with the step position where it was applied
    pub fn stop_laser() -> std::vec::Vec<(u16, step_trace::Steps)> {
        LASER.lock().unwrap().take().unwrap_or_default()
    }

    pub(crate) fn record_laser(thousandths: u16) {
        if let Some(log) = LASER.lock().unwrap().as_mut() {
            log.push((thousandths, step_trace::current()));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_empty_set_changes_nothing() {
        assert!(ToolActions::NONE.is_empty());
        assert!(ToolActions::default().is_empty());
        assert!(!ToolActions::CUTTER_AND_COOLANT_OFF.is_empty());
        let fan = ToolActions { fan_layer: Some(0), ..ToolActions::NONE };
        assert!(!fan.is_empty());
    }

    /// No change is all zeros (see [Switch]): the step executor static is zero-initialized
    /// (`.bss`), not an image in flash as large as its queue
    #[test]
    fn no_change_is_all_zeros() {
        // SAFETY: every field is an `Option` of a type whose discriminants start at 1 (or of an
        // integer): all zeros is `None`
        let zeros: ToolActions = unsafe { core::mem::zeroed() };
        assert_eq!(zeros, ToolActions::NONE);
        assert_eq!(core::mem::size_of::<Option<Switch>>(), 1);
        assert_eq!(core::mem::size_of::<Option<CutterState>>(), 2);
    }

    /// Requests at the same point of the queue apply at the same instant: the newest one of each
    /// output wins, the other outputs keep their own request
    #[test]
    fn the_newest_request_of_each_output_wins() {
        let mut a = ToolActions {
            fan_layer: Some(100),
            cutter: Some(CutterState::Clockwise(40)),
            coolant_mist: Some(Switch::On),
            ..ToolActions::NONE
        };
        a.merge(&ToolActions {
            fan_layer: Some(0),
            coolant_flood: Some(Switch::On),
            ..ToolActions::NONE
        });
        a.merge(&ToolActions::NONE);
        assert_eq!(a.fan_layer, Some(0));
        assert_eq!(a.fan_extra1, None);
        assert_eq!(a.cutter, Some(CutterState::Clockwise(40)));
        assert_eq!(a.coolant_mist, Some(Switch::On));
        assert_eq!(a.coolant_flood, Some(Switch::On));
        a.merge(&ToolActions { cutter: Some(CutterState::Off), ..ToolActions::NONE });
        assert_eq!(a.cutter, Some(CutterState::Off));
    }

    /// One coolant output: on while mist or flood is on, off with M9
    #[test]
    fn the_coolant_is_on_while_mist_or_flood_is_on() {
        let mist = |on| ToolActions { coolant_mist: Some(Switch::from_bool(on)), ..ToolActions::NONE };
        let flood = |on| ToolActions { coolant_flood: Some(Switch::from_bool(on)), ..ToolActions::NONE };
        let m9 = ToolActions { coolant_mist: Some(Switch::Off), coolant_flood: Some(Switch::Off), ..ToolActions::NONE };
        let s = coolant_state(0, &mist(true));
        assert_ne!(s, 0, "M7: on");
        let s = coolant_state(s, &flood(true));
        let s = coolant_state(s, &mist(false));
        assert_ne!(s, 0, "flood still on");
        assert_eq!(coolant_state(s, &ToolActions::NONE), s, "no change");
        assert_eq!(coolant_state(s, &m9), 0, "M9: off");
        assert_eq!(coolant_state(coolant_state(0, &flood(true)), &ToolActions::CUTTER_AND_COOLANT_OFF), 0);
    }

    #[test]
    fn the_cutter_power() {
        assert_eq!(CutterState::Off.power(), 0);
        assert!(!CutterState::Off.is_on());
        assert_eq!(CutterState::Clockwise(30).power(), 30);
        assert_eq!(CutterState::CounterClockwise(70).power(), 70);
        assert!(CutterState::CounterClockwise(70).is_on());
        assert!(!CutterState::Clockwise(0).is_on());
    }

    /// Dynamic power: the power scaled by the speed ratio, capped at full power, off without a
    /// programmed speed
    #[test]
    fn the_dynamic_power_follows_the_speed() {
        assert_eq!(dynamic_power_thousandths(100, Some(1000)), 1000);
        assert_eq!(dynamic_power_thousandths(100, Some(500)), 500);
        assert_eq!(dynamic_power_thousandths(40, Some(1000)), 400);
        assert_eq!(dynamic_power_thousandths(40, Some(250)), 100);
        assert_eq!(dynamic_power_thousandths(80, Some(0)), 0);
        // M220 above 100%: faster than programmed, more power, at most full power
        assert_eq!(dynamic_power_thousandths(50, Some(1500)), 750);
        assert_eq!(dynamic_power_thousandths(100, Some(1500)), 1000);
        assert_eq!(dynamic_power_thousandths(100, Some(u16::MAX)), 1000);
        assert_eq!(dynamic_power_thousandths(100, None), 0);
    }

    /// The layer fan in dynamic mode (`M106 D1`): its M106 power is the minimum (at rest, over the
    /// windows that do not extrude, and at low speed), rising linearly with the speed up to full
    /// power at the speed of its full power and above. Off at power zero. Not in dynamic mode:
    /// `None` (the M106 power applies as it is)
    #[cfg(feature = "with-fan-layer")]
    #[test]
    fn the_dynamic_fan_rises_with_the_speed_from_its_power() {
        let fan = |power: Option<u8>, dynamic: Option<bool>| ToolActions {
            fan_layer: power,
            fan_layer_dynamic: dynamic.map(Switch::from_bool),
            ..ToolActions::NONE
        };
        assert_eq!(dynamic_fan_thousandths(&fan(Some(100), None), 500), None);
        assert_eq!(dynamic_fan_thousandths(&fan(Some(100), Some(false)), 500), None);
        // 5 %: the minimum, at rest and at any speed
        let low = fan(Some(5), Some(true));
        assert_eq!(dynamic_fan_thousandths(&low, 0), Some(50));
        assert_eq!(dynamic_fan_thousandths(&low, 10), Some(59));
        assert_eq!(dynamic_fan_thousandths(&low, 500), Some(525));
        assert_eq!(dynamic_fan_thousandths(&low, 1000), Some(1000));
        // Faster than the speed of full power: full power
        assert_eq!(dynamic_fan_thousandths(&low, 1500), Some(1000));
        assert_eq!(dynamic_fan_thousandths(&low, u16::MAX), Some(1000));
        // Monotonic, from the minimum up to full power
        let mut last = 0;
        for ratio in 0..=1100u16 {
            let p = adaptive_fan_thousandths(40, ratio);
            assert!(p >= last && (400..=1000).contains(&p), "ratio {ratio}: {p}");
            last = p;
        }
        // Full power: always full power
        assert_eq!(dynamic_fan_thousandths(&fan(Some(100), Some(true)), 0), Some(1000));
        // Off (M107, M106 S0, the first layers): off at any speed
        assert_eq!(dynamic_fan_thousandths(&fan(Some(0), Some(true)), 1000), Some(0));
        // Dynamic without a power yet (M106 D1 alone): off
        assert_eq!(dynamic_fan_thousandths(&fan(None, Some(true)), 1000), Some(0));
        // The mode is kept by the newer actions that do not change it (M106 S.. alone)
        let mut state = low;
        state.merge(&fan(Some(50), None));
        assert_eq!(dynamic_fan_thousandths(&state, 0), Some(500));
        assert_eq!(dynamic_fan_thousandths(&state, 500), Some(750));
        state.merge(&fan(None, Some(false)));
        assert_eq!(dynamic_fan_thousandths(&state, 1000), None);
        // Only the mode: not empty
        assert!(!fan(None, Some(false)).is_empty());
    }

    /// In dry run the laser/spindle is never turned on, but it is turned off
    #[test]
    fn dry_run_never_turns_the_cutter_on() {
        let on = ToolActions {
            fan_layer: Some(50),
            cutter: Some(CutterState::Clockwise(80)),
            ..ToolActions::NONE
        };
        let dry = on.for_dry_run();
        assert_eq!(dry.cutter, None);
        assert_eq!(dry.fan_layer, Some(50));
        let off = ToolActions { cutter: Some(CutterState::Off), ..ToolActions::NONE };
        assert_eq!(off.for_dry_run(), off);
    }
}
