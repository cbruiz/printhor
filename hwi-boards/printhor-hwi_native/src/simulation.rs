//! Physical simulation of the native board: the machine the firmware is driving.
//!
//! The mocked peripherals do not just store what the firmware writes: they feed this model, and
//! what the firmware reads back (end-stops, thermistors) comes from it. Everything lives in the
//! native board, so the firmware runs exactly the same code and checks it runs on real hardware.
//!
//! - **Head**: the position of every axis is tracked in steps, from the step pulses and the
//!   direction pins. The head cannot go below step 0 (the minimum of its travel) nor beyond its
//!   travel (the end of the frame), whatever the firmware believes (e.g. after a G92): the
//!   carriage is against the frame, steps are lost. The end-stop of an axis is at step 0, or at
//!   the end of its travel for the axes homed towards their maximum (`HOMING_TO_MAX` of the board
//!   contract): its pin is active there. The end-stops are head axes, also on Core-XY.
//! - **Motors**: the steps of the motors pulsed at the same time (the same tick of the step
//!   executor) are applied together ([step_motors]): on Core-XY a move of the head along X or Y
//!   pulses both motors, and stepping them one after the other would pass through a diagonal
//!   half-step position (e.g. beyond the end-stop of the other axis, where it is) that the head
//!   never takes.
//! - **Heaters**: a first order thermal model per heater, driven by the PWM duty the firmware
//!   applies, and read through the thermistor (β equation) as an ADC sample.
//!
//! The initial state is configurable ([configure_head], [configure_travel], [configure_heater]) and [reset] brings
//! the machine back to it, so every test starts from a known, deterministic situation.

// Parts of the model are unused by machine profiles without heaters or end-stops
#![allow(dead_code)]

use std::sync::Mutex;

/// The axes with a simulated end-stop
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Axis {
    X = 0,
    Y = 1,
    Z = 2,
}

/// Number of axes with a simulated end-stop
pub const NUM_AXES: usize = 3;

/// The default initial position of the head: 100 steps away from every end-stop
pub const DEFAULT_HEAD_POSITION_STEPS: [i64; NUM_AXES] = [100; NUM_AXES];

/// The simulated heaters
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Heater {
    HotEnd = 0,
    HotBed = 1,
    /// The air of a heated enclosure (`with-chamber`)
    Chamber = 2,
    /// The hot-ends of the extra extruders (`NUM_EXTRUDERS` > 1): the second, third and fourth
    HotEnd1 = 3,
    HotEnd2 = 4,
    HotEnd3 = 5,
}

impl Heater {
    const ALL: [Heater; NUM_HEATERS] =
        [Heater::HotEnd, Heater::HotBed, Heater::Chamber, Heater::HotEnd1, Heater::HotEnd2, Heater::HotEnd3];

    /// The hot-end of the extruder `index` (0 to [MAX_EXTRUDERS] - 1)
    pub const fn hot_end(index: usize) -> Heater {
        match index {
            0 => Heater::HotEnd,
            1 => Heater::HotEnd1,
            2 => Heater::HotEnd2,
            _ => Heater::HotEnd3,
        }
    }
}

const NUM_HEATERS: usize = 6;

/// The extruders the simulator drives (`NUM_EXTRUDERS` at most): an E motor and a hot-end each
pub const MAX_EXTRUDERS: usize = 4;

/// The PWM channel that powers each heater (see the board setup)
pub(crate) const HEATER_PWM_CHANNEL: [u8; NUM_HEATERS] = [1, 2, 7, 8, 9, 10];
/// The ADC pin that samples the thermistor of each heater (see the board setup)
pub(crate) const HEATER_ADC_PIN: [u8; NUM_HEATERS] = [23, 24, 25, 26, 27, 28];

/// The thermal behavior of a heater, as a first order model:
///
/// `dT/dt = heating_rate * power - cooling_coefficient * (T - ambient)`
///
/// where `power` is the applied PWM duty (0 to 1). With a constant power the temperature tends
/// exponentially to `ambient + heating_rate * power / cooling_coefficient`, with time constant
/// `1 / cooling_coefficient`.
///
/// The thermistor follows that temperature with a first order lag (`sensor_lag_s`, 0: none):
///
/// `dS/dt = (T - S) / sensor_lag`
///
/// So a heater turned on again while cooling down reads a falling temperature for a while at full
/// power, as a real hot-end does (the heat takes time to reach the thermistor).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThermalProfile {
    /// Ambient temperature (ºC): the temperature of the heater when off for long
    pub ambient_c: f32,
    /// Temperature at the beginning (ºC)
    pub initial_c: f32,
    /// Heating rate at full power, without losses (ºC/s)
    pub heating_rate_c_per_s: f32,
    /// Newton cooling coefficient (1/s)
    pub cooling_coefficient: f32,
    /// Time constant of the thermistor behind the heater (s). 0: it reads the heater temperature
    pub sensor_lag_s: f32,
}

impl ThermalProfile {
    /// A hot-end that heats at full power at 10ºC/s from 25ºC, reaching 200ºC in ~25 seconds
    /// (it would settle at ~358ºC, beyond MAXTEMP, as real cartridges do)
    pub const HOT_END: Self = Self {
        ambient_c: 25.0,
        initial_c: 25.0,
        heating_rate_c_per_s: 10.0,
        cooling_coefficient: 0.03,
        sensor_lag_s: 0.0,
    };
    /// A hot-bed that heats at full power from 25ºC to 60ºC in ~13 seconds
    pub const HOT_BED: Self = Self {
        ambient_c: 25.0,
        initial_c: 25.0,
        heating_rate_c_per_s: 3.0,
        cooling_coefficient: 0.02,
        sensor_lag_s: 0.0,
    };

    /// A heated chamber: a big volume of air, slow (at full power it would settle at 75ºC, with a
    /// time constant of almost 3 minutes: about a minute from 25ºC to 40ºC), and its thermistor
    /// in the air, away from the heater (a lag of 20 s)
    pub const CHAMBER: Self = Self {
        ambient_c: 25.0,
        initial_c: 25.0,
        heating_rate_c_per_s: 0.3,
        cooling_coefficient: 0.006,
        sensor_lag_s: 20.0,
    };

    /// The temperature reached after `dt_s` seconds at constant `power`, from `temp`.
    ///
    /// Exact solution of the model, so the result does not depend on how often it is sampled.
    pub fn evolve(&self, temp: f32, power: f32, dt_s: f32) -> f32 {
        if self.cooling_coefficient <= 0.0 {
            return temp + self.heating_rate_c_per_s * power * dt_s;
        }
        let equilibrium =
            self.ambient_c + self.heating_rate_c_per_s * power / self.cooling_coefficient;
        equilibrium + (temp - equilibrium) * (-self.cooling_coefficient * dt_s).exp()
    }

    /// The temperatures of the heater and of its thermistor after `dt_s` seconds at constant
    /// `power`, from `temp` and `sensor`.
    ///
    /// Exact solution of the model (see [ThermalProfile]), as [Self::evolve].
    pub fn evolve_with_sensor(&self, temp: f32, sensor: f32, power: f32, dt_s: f32) -> (f32, f32) {
        let next = self.evolve(temp, power, dt_s);
        if self.sensor_lag_s <= 0.0 {
            return (next, next);
        }
        let a = 1.0 / self.sensor_lag_s;
        let lag = (-a * dt_s).exp();
        let k = self.cooling_coefficient;
        let sensor = if k <= 0.0 {
            // T(t) = T0 + r t: the sensor follows it r * lag behind
            let r = self.heating_rate_c_per_s * power;
            next - r * self.sensor_lag_s + (sensor - temp + r * self.sensor_lag_s) * lag
        } else {
            // T(t) = E + D e^(-k t)
            let equilibrium = self.ambient_c + self.heating_rate_c_per_s * power / k;
            let d = temp - equilibrium;
            if (a - k).abs() < 1e-6 {
                equilibrium + (sensor - equilibrium + a * d * dt_s) * lag
            } else {
                let c = d * a / (a - k);
                equilibrium + c * (-k * dt_s).exp() + (sensor - equilibrium - c) * lag
            }
        };
        (next, sensor)
    }
}

/// The thermistor and ADC that read a heater
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Thermistor {
    pub beta: f32,
    pub nominal_resistance: f32,
    pub pull_up_resistance: f32,
}

impl Thermistor {
    /// The 12-bit ADC sample of the thermistor at `temp_c`: the inverse of the conversion done by
    /// the firmware (β equation and voltage divider).
    pub fn sample(&self, temp_c: f32) -> u16 {
        let r = self.nominal_resistance
            * (self.beta * (1.0 / (temp_c + 273.15) - 1.0 / 298.15)).exp();
        let sample = 4095.0 * r / (r + self.pull_up_resistance);
        sample.round().clamp(0.0, 4095.0) as u16
    }
}

#[derive(Clone, Copy)]
struct HeaterState {
    profile: ThermalProfile,
    temp_c: f32,
    /// What the thermistor reads (see [ThermalProfile::sensor_lag_s])
    sensor_c: f32,
    power: f32,
    last_update: Option<embassy_time::Instant>,
}

impl HeaterState {
    const fn new(profile: ThermalProfile) -> Self {
        Self {
            profile,
            temp_c: profile.initial_c,
            sensor_c: profile.initial_c,
            power: 0.0,
            last_update: None,
        }
    }

    /// Integrates the model up to now with the power applied since the last update
    fn update(&mut self) {
        let now = embassy_time::Instant::now();
        if let Some(last) = self.last_update {
            let dt_s = (now - last).as_micros() as f32 / 1_000_000.0;
            (self.temp_c, self.sensor_c) =
                self.profile.evolve_with_sensor(self.temp_c, self.sensor_c, self.power, dt_s);
        }
        self.last_update = Some(now);
    }
}

struct Machine {
    /// Initial head position (steps)
    initial_head: [i64; NUM_AXES],
    /// Travel of each axis (steps from the end-stop to the end of the frame).
    /// `None`: the world size of the board contract.
    travel: Option<[i64; NUM_AXES]>,
    /// Position of each motor (steps). For cartesian machines, the position of each axis.
    motors: [i64; NUM_AXES],
    /// Last direction applied to each motor (true: towards positive)
    forward: [bool; NUM_AXES],
    /// Thermal profile of each heater the machine starts with
    profiles: [ThermalProfile; NUM_HEATERS],
    heaters: [HeaterState; NUM_HEATERS],
    /// The filament pushed by each E motor (steps, signed): only with more than one extruder
    extruders: [i64; MAX_EXTRUDERS],
    /// The surface of the bed (see [configure_bed]); `None`: flat, at Z 0
    bed: Option<BedSurface>,
}

/// The height of the bed (Z steps) under the head at X, Y (steps from the end-stops)
pub type BedSurface = fn(i64, i64) -> i64;

impl Machine {
    const fn new() -> Self {
        Self {
            initial_head: DEFAULT_HEAD_POSITION_STEPS,
            travel: None,
            motors: head_to_motors(DEFAULT_HEAD_POSITION_STEPS),
            forward: [true; NUM_AXES],
            profiles: [
                ThermalProfile::HOT_END,
                ThermalProfile::HOT_BED,
                ThermalProfile::CHAMBER,
                ThermalProfile::HOT_END,
                ThermalProfile::HOT_END,
                ThermalProfile::HOT_END,
            ],
            heaters: [
                HeaterState::new(ThermalProfile::HOT_END),
                HeaterState::new(ThermalProfile::HOT_BED),
                HeaterState::new(ThermalProfile::CHAMBER),
                HeaterState::new(ThermalProfile::HOT_END),
                HeaterState::new(ThermalProfile::HOT_END),
                HeaterState::new(ThermalProfile::HOT_END),
            ],
            extruders: [0; MAX_EXTRUDERS],
            bed: None,
        }
    }

    fn reset(&mut self) {
        self.motors = head_to_motors(self.initial_head);
        self.forward = [true; NUM_AXES];
        self.extruders = [0; MAX_EXTRUDERS];
        for (h, profile) in self.heaters.iter_mut().zip(self.profiles.iter()) {
            *h = HeaterState::new(*profile);
        }
    }
}

static MACHINE: Mutex<Machine> = Mutex::new(Machine::new());

/// Serializes the unit tests that change the (global) machine
#[cfg(test)]
static SIM_TEST_LOCK: Mutex<()> = Mutex::new(());

fn machine() -> std::sync::MutexGuard<'static, Machine> {
    // A panicking test must not break the following ones
    MACHINE.lock().unwrap_or_else(|e| e.into_inner())
}

//#region Kinematics of the head

// The head position is kept in "doubled" world units so Core-XY needs no fractions:
// for cartesian machines the motors are the axes; for Core-XY A = X + Y, B = X - Y.

#[cfg(not(feature = "with-motion-core-xy-kinematics"))]
const fn head_to_motors(head: [i64; NUM_AXES]) -> [i64; NUM_AXES] {
    head
}

#[cfg(not(feature = "with-motion-core-xy-kinematics"))]
const fn motors_to_head(motors: [i64; NUM_AXES]) -> [i64; NUM_AXES] {
    motors
}

#[cfg(feature = "with-motion-core-xy-kinematics")]
const fn head_to_motors(head: [i64; NUM_AXES]) -> [i64; NUM_AXES] {
    [head[0] + head[1], head[0] - head[1], head[2]]
}

/// For Core-XY, X and Y are doubled (2X = A + B, 2Y = A - B): only the sign matters
#[cfg(feature = "with-motion-core-xy-kinematics")]
const fn motors_to_head(motors: [i64; NUM_AXES]) -> [i64; NUM_AXES] {
    [motors[0] + motors[1], motors[0] - motors[1], motors[2]]
}

//#endregion

/// The travel of each axis according to the board contract: world size * steps per world unit.
/// Unlimited when the world is not cartesian-like (the axes of the head are not the world axes).
fn default_travel() -> [i64; NUM_AXES] {
    cfg_if::cfg_if! {
        if #[cfg(all(feature = "with-motion", not(any(
            feature = "with-motion-delta-kinematics",
            feature = "with-motion-anthropomorphic-kinematics"))))] {
            use printhor_hwa_common::HwiContract;
            use printhor_hwa_common::math::CoordSel;
            type C = crate::board::Contract;
            let mut travel = [i64::MAX; NUM_AXES];
            // Head axes in order (X, Y, Z): only the enabled ones are limited
            let axes: [Option<CoordSel>; NUM_AXES] = [
                #[cfg(feature = "with-x-axis")] Some(CoordSel::X),
                #[cfg(not(feature = "with-x-axis"))] None,
                #[cfg(feature = "with-y-axis")] Some(CoordSel::Y),
                #[cfg(not(feature = "with-y-axis"))] None,
                #[cfg(feature = "with-z-axis")] Some(CoordSel::Z),
                #[cfg(not(feature = "with-z-axis"))] None,
            ];
            for (i, coord) in axes.iter().enumerate() {
                let Some(coord) = coord else { continue };
                let size = C::DEFAULT_WORLD_SIZE_FU.get_coord(*coord).map(|v| v.to_f64());
                let units = C::DEFAULT_UNITS_PER_WU.get_coord(*coord).map(|v| v.to_f64());
                let micro_steps = C::DEFAULT_MICRO_STEPS_PER_AXIS.get_coord(*coord);
                if let (Some(size), Some(units), Some(micro_steps)) = (size, units, micro_steps) {
                    travel[i] = (size * units * f64::from(micro_steps)).round() as i64;
                }
            }
            travel
        }
        else {
            [i64::MAX; NUM_AXES]
        }
    }
}

/// The limits of the head, in the units of [motors_to_head]
fn head_limits(m: &Machine) -> [i64; NUM_AXES] {
    let travel = m.travel.unwrap_or_else(default_travel);
    #[cfg(feature = "with-motion-core-xy-kinematics")]
    let travel = [travel[0].saturating_mul(2), travel[1].saturating_mul(2), travel[2]];
    travel
}

//#region Head API

/// Sets the travel of each axis (steps from the end-stop to the end of the frame).
/// `None` restores the world size of the board contract.
pub fn configure_travel(travel_steps: Option<[i64; NUM_AXES]>) {
    machine().travel = travel_steps;
}

/// Sets the position (steps from the end-stop of each axis) the head starts at, and moves it
/// there. Negative values are taken as 0 (at the end-stop).
pub fn configure_head(position_steps: [i64; NUM_AXES]) {
    let mut m = machine();
    m.initial_head = position_steps.map(|v| v.max(0));
    m.motors = head_to_motors(m.initial_head);
}

/// The current position of the head (steps from the end-stop of each axis)
pub fn head_position() -> [i64; NUM_AXES] {
    let head = motors_to_head(machine().motors);
    #[cfg(feature = "with-motion-core-xy-kinematics")]
    let head = [head[0] / 2, head[1] / 2, head[2]];
    head
}

/// The current position of each motor (steps). For cartesian machines, the head position.
pub fn motor_position() -> [i64; NUM_AXES] {
    machine().motors
}

/// Whether the end-stop of the axis is at the end of its travel (the axis is homed towards its
/// maximum, see `HOMING_TO_MAX` of the board contract) instead of at its step 0
fn end_stop_at_max(axis: Axis) -> bool {
    cfg_if::cfg_if! {
        // Only X and Y can home towards their maximum
        if #[cfg(all(feature = "with-motion",
            any(feature = "with-x-axis", feature = "with-y-axis"),
            not(any(
                feature = "with-motion-delta-kinematics",
                feature = "with-motion-anthropomorphic-kinematics"))))] {
            use printhor_hwa_common::HwiContract;
            use printhor_hwa_common::math::CoordSel;
            let coord = match axis {
                #[cfg(feature = "with-x-axis")]
                Axis::X => CoordSel::X,
                #[cfg(feature = "with-y-axis")]
                Axis::Y => CoordSel::Y,
                _ => return false,
            };
            crate::board::Contract::HOMING_TO_MAX.contains(coord)
        }
        else {
            let _ = axis;
            false
        }
    }
}

/// Sets the surface of the bed (a bed that is not flat, for the bed leveling): the Z end-stop (the
/// probe) triggers where the head is at it or below, under the head (the probe offset is part of
/// the surface). It must be at Z 0 or above (the end of the Z travel). `None`: flat, at Z 0
pub fn configure_bed(surface: Option<BedSurface>) {
    machine().bed = surface;
}

/// The height of the bed (Z steps) under the head at X, Y (steps): 0 on a flat bed
pub fn bed_height(x: i64, y: i64) -> i64 {
    machine().bed.map_or(0, |surface| surface(x, y))
}

/// Whether the end-stop of the axis is active (the head is at it)
pub fn end_stop_active(axis: Axis) -> bool {
    let m = machine();
    let head = motors_to_head(m.motors)[axis as usize];
    // The Z end-stop (the probe) touches the bed under the head
    let floor = match (axis as usize, m.bed) {
        (2, Some(surface)) => {
            let at = motors_to_head(m.motors);
            #[cfg(feature = "with-motion-core-xy-kinematics")]
            let at = [at[0] / 2, at[1] / 2, at[2]];
            surface(at[0], at[1])
        }
        _ => 0,
    };
    match end_stop_at_max(axis) {
        true => head >= head_limits(&m)[axis as usize],
        false => head <= floor,
    }
}

/// The direction pin of a motor was set
pub(crate) fn set_direction(motor: Axis, forward: bool) {
    machine().forward[motor as usize] = forward;
}

/// A step pulse on a motor. It is lost when it would take the head beyond its travel.
pub(crate) fn step(motor: Axis) {
    step_motors(&[motor]);
}

/// The step pulses on several motors at the same time (the same tick). They are applied together:
/// the head goes from where it is to where all of them take it. When that is beyond its travel
/// (the head against the frame), they are applied one by one, and each one that would take the
/// head beyond its travel is lost.
pub(crate) fn step_motors(motors: &[Axis]) {
    let mut m = machine();
    let limits = head_limits(&m);
    let within = |motors: &[i64; NUM_AXES]| {
        motors_to_head(*motors)
            .iter()
            .zip(limits.iter())
            .all(|(v, max)| *v >= 0 && v <= max)
    };
    let delta = |m: &Machine, motor: Axis| if m.forward[motor as usize] { 1 } else { -1 };
    let mut next = m.motors;
    for motor in motors {
        next[*motor as usize] += delta(&m, *motor);
    }
    if within(&next) {
        m.motors = next;
        return;
    }
    for motor in motors {
        let mut next = m.motors;
        next[*motor as usize] += delta(&m, *motor);
        if within(&next) {
            m.motors = next;
        }
    }
}

/// A step pulse on the E motor of the extruder `index` (`NUM_EXTRUDERS` > 1), towards extrusion
/// when `forward`
#[cfg(all(feature = "with-e-axis", multi_extruder))]
pub(crate) fn step_extruder(index: u8, forward: bool) {
    if let Some(e) = machine().extruders.get_mut(index as usize) {
        *e += if forward { 1 } else { -1 };
    }
}

/// The filament pushed by the E motor of the extruder `index` since the last reset (steps,
/// signed). Counted with more than one extruder only (`NUM_EXTRUDERS` > 1)
pub fn extruder_position(index: usize) -> i64 {
    machine().extruders.get(index).copied().unwrap_or(0)
}

//#endregion

//#region Heater API

/// Sets the thermal behavior of a heater, and brings it to the initial state of the profile
pub fn configure_heater(heater: Heater, profile: ThermalProfile) {
    let mut m = machine();
    m.profiles[heater as usize] = profile;
    m.heaters[heater as usize] = HeaterState::new(profile);
}

/// Forces the temperature of a heater (and of its thermistor) now (e.g. to simulate a cold draft
/// or a sensor glitch). The model goes on from it.
pub fn set_heater_temperature(heater: Heater, temp_c: f32) {
    let mut m = machine();
    let h = &mut m.heaters[heater as usize];
    h.update();
    h.temp_c = temp_c;
    h.sensor_c = temp_c;
}

/// The current temperature of a heater as its thermistor reads it (ºC): the heater temperature
/// itself without a sensor lag (see [ThermalProfile::sensor_lag_s])
pub fn heater_temperature(heater: Heater) -> f32 {
    let mut m = machine();
    let h = &mut m.heaters[heater as usize];
    h.update();
    h.sensor_c
}

/// The power (0 to 1) the firmware is applying to a heater
pub fn heater_power(heater: Heater) -> f32 {
    machine().heaters[heater as usize].power
}

/// The duty of a PWM channel changed: it is the power of the heater it drives (if any)
pub(crate) fn set_pwm_power(channel: u8, power: f32) {
    if let Some(i) = HEATER_PWM_CHANNEL.iter().position(|c| *c == channel) {
        let mut m = machine();
        let h = &mut m.heaters[i];
        // The previous power applied until now
        h.update();
        h.power = power.clamp(0.0, 1.0);
    }
}

/// The heater whose thermistor is read by the ADC pin (if any) and its current temperature
pub(crate) fn thermistor_temperature(adc_pin: u8) -> Option<(Heater, f32)> {
    let i = HEATER_ADC_PIN.iter().position(|p| *p == adc_pin)?;
    let heater = Heater::ALL[i];
    Some((heater, heater_temperature(heater)))
}

//#endregion

/// Brings the machine back to the configured initial state: the head at its initial position
/// and the heaters at the initial temperature of their profile, off.
pub fn reset() {
    machine().reset();
}

/// Restores the default configuration (see [DEFAULT_HEAD_POSITION_STEPS], [ThermalProfile::HOT_END]
/// and [ThermalProfile::HOT_BED]) and resets the machine.
pub fn reset_to_defaults() {
    *machine() = Machine::new();
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The simultaneous steps of the motors are applied together: on Core-XY, a move of the head
    /// along Y with X at its end-stop does not lose the step of the motor pulsed first (the
    /// diagonal half-step it would pass through is beyond the X end-stop)
    #[test]
    #[cfg(all(feature = "with-x-axis", feature = "with-y-axis"))]
    fn simultaneous_steps_never_pass_through_an_intermediate_position() {
        let _guard = SIM_TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        configure_travel(Some([1000, 1000, 1000]));
        configure_head([0, 10, 10]);
        // Towards -Y. Core-XY: A = X + Y backwards and B = X - Y forwards (cartesian: Y alone)
        #[cfg(feature = "with-motion-core-xy-kinematics")]
        let (pulses, forward): (&[Axis], [bool; 2]) = (&[Axis::X, Axis::Y], [false, true]);
        #[cfg(not(feature = "with-motion-core-xy-kinematics"))]
        let (pulses, forward): (&[Axis], [bool; 2]) = (&[Axis::Y], [true, false]);
        set_direction(Axis::X, forward[0]);
        set_direction(Axis::Y, forward[1]);
        for _ in 0..10 {
            step_motors(pulses);
        }
        assert_eq!(head_position(), [0, 0, 10]);
        assert!(end_stop_active(Axis::X));
        assert!(end_stop_active(Axis::Y));
        // Against the end-stops (the frame), the steps are lost: the head stays there
        step_motors(pulses);
        assert_eq!(head_position(), [0, 0, 10]);
        reset_to_defaults();
    }

    /// Stepping one motor at a time still works (and its steps are lost beyond the travel)
    #[test]
    #[cfg(all(feature = "with-x-axis", feature = "with-y-axis", not(feature = "with-motion-core-xy-kinematics")))]
    fn single_steps_stop_at_the_travel_limits() {
        let _guard = SIM_TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        configure_travel(Some([3, 3, 3]));
        configure_head([2, 0, 0]);
        set_direction(Axis::X, true);
        for _ in 0..5 {
            step(Axis::X);
        }
        assert_eq!(head_position(), [3, 0, 0]);
        assert_eq!(motor_position(), [3, 0, 0]);
        reset_to_defaults();
    }

    #[test]
    fn thermal_model_is_exact_whatever_the_sampling() {
        let p = ThermalProfile::HOT_END;
        let once = p.evolve(25.0, 1.0, 10.0);
        let mut stepped = 25.0;
        for _ in 0..1000 {
            stepped = p.evolve(stepped, 1.0, 0.01);
        }
        assert!((once - stepped).abs() < 1e-2, "{} vs {}", once, stepped);
        // Off, it cools down to the ambient
        assert!((p.evolve(200.0, 0.0, 1e4) - p.ambient_c).abs() < 1e-3);
    }

    #[test]
    fn sensor_lag_is_exact_whatever_the_sampling() {
        for p in [
            ThermalProfile { sensor_lag_s: 8.0, ..ThermalProfile::HOT_END },
            // The lag equal to the cooling time constant
            ThermalProfile { sensor_lag_s: 1.0 / 0.03, ..ThermalProfile::HOT_END },
            // Without losses
            ThermalProfile { sensor_lag_s: 8.0, cooling_coefficient: 0.0, ..ThermalProfile::HOT_END },
        ] {
            let once = p.evolve_with_sensor(200.0, 210.0, 1.0, 10.0);
            let mut stepped = (200.0, 210.0);
            for _ in 0..1000 {
                stepped = p.evolve_with_sensor(stepped.0, stepped.1, 1.0, 0.01);
            }
            assert!((once.0 - stepped.0).abs() < 1e-2, "{:?} vs {:?}", once, stepped);
            assert!((once.1 - stepped.1).abs() < 1e-2, "{:?} vs {:?}", once, stepped);
        }
        // Without a lag, the sensor reads the heater
        let p = ThermalProfile::HOT_END;
        let (t, s) = p.evolve_with_sensor(25.0, 25.0, 1.0, 3.0);
        assert_eq!(t, s);
    }

    /// Turned on again while cooling down, the sensor goes on falling for a while at full power
    #[test]
    fn a_lagging_sensor_dips_when_reheating() {
        let p = ThermalProfile { heating_rate_c_per_s: 6.0, cooling_coefficient: 0.02, sensor_lag_s: 8.0, ..ThermalProfile::HOT_END };
        let (t, s) = p.evolve_with_sensor(200.0, 200.0, 0.0, 10.0);
        assert!(s > t, "the sensor lags behind the cooling heater: {} {}", t, s);
        let (_, s1) = p.evolve_with_sensor(t, s, 1.0, 2.0);
        assert!(s1 < s, "at full power, the sensor still falls: {} -> {}", s, s1);
        let (_, s2) = p.evolve_with_sensor(t, s, 1.0, 10.0);
        assert!(s2 > s1, "then it rises: {} -> {}", s1, s2);
    }

    #[test]
    fn thermistor_sample_inverts_the_beta_equation() {
        let t = Thermistor {
            beta: 3950.0,
            nominal_resistance: 100_000.0,
            pull_up_resistance: 4700.0,
        };
        for temp in [25.0f32, 60.0, 200.0, 250.0] {
            let s = t.sample(temp) as f32;
            let r = s * t.pull_up_resistance / (4095.0 - s);
            let back = 1.0 / ((r / t.nominal_resistance).ln() / t.beta + 1.0 / 298.15) - 273.15;
            assert!((back - temp).abs() < 1.5, "{} -> {}", temp, back);
        }
    }
}
