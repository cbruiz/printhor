//! Motion Configuration
use crate::hwa;
#[allow(unused)]
use hwa::Contract;
#[allow(unused)]
use hwa::HwiContract;
use hwa::SyncMutexStrategy;
use hwa::math::{CoordSel, Real, TVector};

/// Configuration structure for motion parameters.
///
/// This structure holds various configuration parameters for controlling motion in a system.
/// It includes maximum acceleration, speed, jerk, travel speed, units per space magnitude,
/// machine bounds, micro-stepping values, flow rate, and speed rate.
///
/// # Fields
///
/// * `min_speed_su` - A `TVector` representing the minimum speed for the motion in `space_units`/s that discrete a single step does
/// * `max_speed_su` - A `TVector` representing the maximum speed for the motion in `space_units`/s that the hardware can provide
/// * `max_accel_su` - A `TVector` representing the maximum acceleration for the motion in `space_units`/s^2
/// * `max_jerk_su` - A `TVector` representing the maximum jerk for the motion in `space_units`/s^3
/// * `default_travel_speed` - The default travel speed in `space_units`/s.
/// * `units_per_space_magnitude` - A `TVector` representing the scale of `space_unit` by `space_magnitude`, not considering micro-stepping.
/// * `micro_steps_per_axis` - A `TVector` representing the micro-stepping scale for each axis.
/// * `world_center_fu` - A `TVector` representing the machine's world center.
/// * `world_size_wu` - A `TVector` representing the machine's world size.
/// * `tool_offset_fu` - The offset of the active tool from the nozzle (the laser/spindle of an FDM machine, `T<NUM_EXTRUDERS>`): it shifts the logical frame along with the home offsets
/// * `probe_offset_fu` - The tool to probe offset in world units: the probe position relative to the nozzle tip (M851)
/// * `flow_rate` - The flow rate for the motion, represented as a percentage.
/// * `speed_rate` - The speed rate for the motion, represented as a percentage.
/// # Example
///
/// ```rust
/// use printhor_hwa_common as hwa;
///
/// type MotionConfigMutexType = hwa::NoopRawMutexType;
///
/// let motion_config = hwa::make_static_controller!(
///     "MotionConfig",
///     MotionConfigMutexType,
///     hwa::controllers::MotionConfig,
///     hwa::controllers::MotionConfig::new()
///  );
/// ```

pub struct MotionConfig {
    cfg: hwa::StaticSyncController<hwa::types::MotionConfigMutexStrategy>,
}

impl MotionConfig {
    pub fn new(cfg: hwa::StaticSyncController<hwa::types::MotionConfigMutexStrategy>) -> Self {
        Self { cfg }
    }

    // Set max acceleration in space_units/s
    pub fn set_max_speed(&self, speed: TVector<Real>) {
        self.cfg.apply_mut(|m| {
            m.max_speed_su = speed;
        });
        hwa::info!(
            "[MotionConfig:UserConf] Max speed set to {:#?} {}/s",
            speed,
            Contract::SPACE_UNIT_MAGNITUDE
        );
    }
    /// Set max acceleration in space_units/s^2
    pub fn set_max_accel(&self, accel: TVector<Real>) {
        self.cfg.apply_mut(|m| {
            m.max_accel_su.assign(CoordSel::all_axis(), &accel);
        });
        hwa::info!(
            "[MotionConfig:UserConf] Max accel set to {:#?} {}/s^2",
            accel,
            Contract::SPACE_UNIT_MAGNITUDE
        );
    }
    //Set max jerk in space_units/s^3
    pub fn set_max_jerk(&self, jerk: TVector<Real>) {
        self.cfg.apply_mut(|m| {
            m.max_jerk_su.assign(CoordSel::all_axis(), &jerk);
        });
        hwa::info!(
            "[MotionConfig:UserConf] Max jerk set to {:#?} {}/s^3",
            jerk,
            Contract::SPACE_UNIT_MAGNITUDE
        );
    }
    pub fn set_flow_rate(&self, rate: u16) {
        self.cfg.apply_mut(|m| {
            m.flow_rate = rate;
        });
    }

    pub fn set_space_units_per_world_unit(&self, upm: TVector<Real>) {
        self.cfg.apply_mut(|m| {
            m.units_per_space_magnitude = upm;
        });
        hwa::info!(
            "[MotionConfig:MachineConf] Space units per {} set to {:#?}",
            Contract::SPACE_UNIT_MAGNITUDE,
            upm
        );
    }

    pub fn set_speed_rate(&self, rate: u16) {
        self.cfg.apply_mut(|m| {
            m.speed_rate = rate;
        });
    }

    pub fn set_default_travel_speed(&self, speed: Real) {
        self.cfg.apply_mut(|m| {
            m.default_travel_speed = speed;
        });
        hwa::info!(
            "[MotionConfig:UserConf] Default travel speed set to {:#?} {}/s",
            speed,
            Contract::SPACE_UNIT_MAGNITUDE
        );
    }

    pub fn set_micro_steps_per_axis(&self, micro_steps: TVector<u16>) {
        self.cfg.apply_mut(|m| {
            m.micro_steps_per_axis = micro_steps;
        });
        hwa::info!(
            "[MotionConfig:MachineConf] Micro-steps per space unit set to {:#?}",
            micro_steps
        );
    }

    pub fn set_world_center(&self, center: TVector<Real>) {
        self.cfg.apply_mut(|m| {
            m.world_center_fu = center;
        });
        hwa::info!(
            "[MotionConfig:MachineConf] World center (reference zero) set to [{:?}] {}",
            center,
            Contract::WORLD_UNIT_MAGNITUDE,
        );
    }

    /// The world center (`DEFAULT_WORLD_CENTER_FU`, frame coordinates): the middle of the bed, the
    /// world size box around it, within which `G29` probes
    #[cfg(feature = "with-mesh-leveling")]
    pub fn get_world_center(&self) -> TVector<Real> {
        self.cfg.apply(|m| m.world_center_fu)
    }

    pub fn set_world_size(&self, size: TVector<Real>) {
        self.cfg.apply_mut(|m| m.world_size_wu = size);
        hwa::info!(
            "[MotionConfig:MachineConf] World size set to [{:?}] {}",
            size,
            Contract::WORLD_UNIT_MAGNITUDE,
        );
        hwa::info!(
            "[MotionConfig:MachineConf] World bounds updated to: [ [{:?}], [{:?}] ] {}",
            -(size / hwa::math::TWO),
            (size / hwa::math::TWO),
            Contract::WORLD_UNIT_MAGNITUDE,
        );
    }

    /// Sets the offset of the active tool from the nozzle tip (zero for a nozzle): the logical
    /// positions are then those of its tip (logical = native + home offsets + tool offset). The
    /// position held by the motion is not shifted here (see the tool change of the G-code
    /// processor)
    pub fn set_tool_offset(&self, mut offset: TVector<Real>) {
        offset.set_coord(CoordSel::motion_relevant_axis().complement(), None);
        self.cfg.apply_mut(|m| m.tool_offset_fu = offset);
        hwa::debug!(
            "[MotionConfig:MachineConf] Tool offset updated to: [{:?}] {}",
            offset,
            Contract::WORLD_UNIT_MAGNITUDE,
        );
    }

    /// The offset of the active tool from the nozzle tip (zero for a nozzle)
    pub fn get_tool_offset(&self) -> TVector<Real> {
        self.cfg.apply(|m| m.tool_offset_fu)
    }

    /// The laser/spindle tool offset (`M218`), on an FDM machine with both: the tip of the laser or
    /// spindle relative to the probe (where it triggers), or to the nozzle tip without a probe
    #[cfg(laser_spindle_tool)]
    pub fn get_laser_spindle_offset(&self) -> TVector<Real> {
        self.cfg.apply(|m| m.laser_spindle_offset_fu)
    }

    /// The offset of the laser/spindle tip from the nozzle tip: the offset of its frame (see
    /// [Self::set_tool_offset]). With a probe, the laser/spindle tool offset (`M218`) is from the
    /// probe: the probe offset (`M851`, from the nozzle) plus it. The laser or the spindle and the
    /// probe are fixed to the carriage, the nozzle tip is not (a new nozzle, its Z offset measured
    /// again): `M218` stays right when `M851` changes. Without a probe, from the nozzle
    #[cfg(laser_spindle_tool)]
    pub fn get_laser_spindle_tool_offset(&self) -> TVector<Real> {
        self.cfg.apply(|m| {
            #[allow(unused_mut)]
            let mut offset = m.laser_spindle_offset_fu;
            #[cfg(feature = "with-probe")]
            offset.apply_values(|coord, v| Some(*v + m.probe_offset_fu.get_coord(coord).unwrap_or(hwa::math::ZERO)));
            offset
        })
    }

    /// Sets the laser/spindle tool offset (`M218`) of the given axes. Not applied to the frame
    /// here, even with the laser/spindle selected (see the tool change of the G-code processor)
    #[cfg(laser_spindle_tool)]
    pub fn update_laser_spindle_offset(&self, offset: &TVector<Real>) {
        let mut offset = *offset;
        offset.set_coord(CoordSel::motion_relevant_axis().complement(), None);
        self.cfg.apply_mut(|m| {
            m.laser_spindle_offset_fu
                .assign_if_set(CoordSel::motion_relevant_axis(), &offset);
        });
    }

    /// The shift of the logical frame from the native one: the home offsets (M206) plus the offset
    /// of the active tool
    fn frame_offset(&self) -> TVector<Real> {
        self.cfg.apply(|m| {
            let mut offset = m.home_offset_fu;
            offset.apply_values(|coord, v| Some(*v + m.tool_offset_fu.get_coord(coord).unwrap_or(hwa::math::ZERO)));
            offset
        })
    }

    /// The tool to probe offset (M851): the probe position relative to the nozzle tip (world units).
    /// The probing runs with the nozzle selected (`G29`, `G30`)
    pub fn get_probe_offset(&self) -> TVector<Real> {
        self.cfg.apply(|m| m.probe_offset_fu)
    }

    /// Sets the probe offset (M851) of the given axis
    pub fn update_probe_offset(&self, offset: &TVector<Real>) {
        let mut offset = *offset;
        offset.set_coord(CoordSel::motion_relevant_axis().complement(), None);
        self.cfg.apply_mut(|m| {
            m.probe_offset_fu
                .assign_if_set(CoordSel::motion_relevant_axis(), &offset);
        });
    }

    pub fn set_probe_offset(&self, mut offset: TVector<Real>) {
        offset.set_coord(CoordSel::motion_relevant_axis().complement(), None);
        self.cfg.apply_mut(|m| m.probe_offset_fu = offset);
        hwa::info!(
            "[MotionConfig:MachineConf] Tool to probe offset updated to world: [{:?}] {}",
            offset,
            Contract::WORLD_UNIT_MAGNITUDE,
        );
    }

    /// Sets the home offsets (M206) of the given axis (E is ignored)
    pub fn update_home_offset(&self, offset: &TVector<Real>) {
        let mut offset = *offset;
        offset.set_coord(CoordSel::motion_relevant_axis().complement(), None);
        self.cfg.apply_mut(|m| {
            m.home_offset_fu
                .assign_if_set(CoordSel::motion_relevant_axis(), &offset);
        });
    }

    /// The home offsets (M206) in world units
    pub fn get_home_offset(&self) -> TVector<Real> {
        self.cfg.apply(|m| m.home_offset_fu)
    }

    /// The logical position of the machine right after homing: the homing point shifted by the
    /// home offsets (M206) and the offset of the active tool
    pub fn get_logical_homing_point(&self) -> TVector<Real> {
        let offset = self.frame_offset();
        let mut point = Contract::DEFAULT_WORLD_ORIGIN_WU;
        point.apply_values(|coord, v| Some(*v + offset.get_coord(coord).unwrap_or(hwa::math::ZERO)));
        point
    }

    /// The native (machine) position of the end-stops of X and Y (the other axes as the homing
    /// point): where the homing of an axis alone leaves it. The homing point (the minimum of the
    /// travel) for the axes homed towards their minimum, and the homing point plus the machine
    /// bounds for the ones homed towards their maximum ([HwiContract::HOMING_TO_MAX])
    pub fn get_native_endstop_position(&self) -> TVector<Real> {
        #[allow(unused_mut)]
        let mut point = Contract::DEFAULT_WORLD_ORIGIN_WU;
        #[allow(unused)]
        let bounds = self.get_machine_bounds();
        #[cfg(any(feature = "with-x-axis", feature = "with-y-axis"))]
        for coord in hwa::controllers::HomingPlan::homed_to_max().iter() {
            if let (Some(home), Some(size)) = (point.get_coord(coord), bounds.get_coord(coord)) {
                point.set_coord(coord, Some(home + size));
            }
        }
        point
    }

    /// The native (machine) safe homing point, where the homing (`G28`) samples Z, as Marlin with
    /// `Z_SAFE_HOMING`: X and Y at the Z probe point (the Z probe point
    /// [Contract::DEFAULT_Z_PROBE_POINT_FU], by default the center of the travel, minus the probe
    /// XY offset so that the probe is over it, within the machine bounds), and Z
    /// [homing_z_clearance](hwa::drivers::motion_driver::homing_z_clearance) above the plane where
    /// the Z end-stop (or the probe) triggered. With the probe the nozzle is `-probe_offset.z`
    /// above the bed there (Marlin's convention: a negative offset is a probe below the nozzle),
    /// so the bed plane is at the Z of the homing point (Z0 when it is 0, Marlin's `Z_MIN_POS`).
    pub fn get_native_safe_homing_point(&self) -> TVector<Real> {
        #[allow(unused_mut)]
        let mut point = Contract::DEFAULT_WORLD_ORIGIN_WU;
        #[allow(unused)]
        let bounds = self.get_machine_bounds();
        #[allow(unused)]
        let probe = self.get_probe_offset();
        #[allow(unused)]
        let probe_offset = |coord: CoordSel| {
            if cfg!(feature = "with-probe") {
                probe.get_coord(coord).unwrap_or(hwa::math::ZERO)
            } else {
                hwa::math::ZERO
            }
        };
        // A Cartesian head parks over the centre of the bed, a clearance above it. Not a joint space
        // machine (anthropomorphic legs): X/Y/Z are the coordinates of its first leg, whose homing
        // point is the home pose, as for every other leg
        #[cfg(all(
            any(feature = "with-x-axis", feature = "with-y-axis"),
            not(feature = "with-motion-anthropomorphic-kinematics")
        ))]
        for coord in [CoordSel::X, CoordSel::Y] {
            if let (Some(home), Some(size)) = (point.get_coord(coord), bounds.get_coord(coord)) {
                // Where the probe goes, from the start of the travel: the Z probe point, or the
                // center of the travel
                #[cfg(feature = "with-probe")]
                let target = Contract::DEFAULT_Z_PROBE_POINT_FU
                    .get_coord(coord)
                    .map(|p| p - home)
                    .unwrap_or(size * hwa::math::HALF);
                #[cfg(not(feature = "with-probe"))]
                let target = size * hwa::math::HALF;
                let safe = (target - probe_offset(coord))
                    .max(hwa::math::ZERO)
                    .min(size);
                point.set_coord(coord, Some(home + safe));
            }
        }
        #[cfg(all(feature = "with-z-axis", not(feature = "with-motion-anthropomorphic-kinematics")))]
        if let Some(z) = point.z {
            point.z = Some(
                z - probe_offset(CoordSel::Z) + hwa::drivers::motion_driver::homing_z_clearance(),
            );
        }
        point
    }

    /// The travel of the axes in logical coordinates `(min, max)`: from the end-stop (the homing
    /// point) to the end of the frame (the machine bounds), shifted by the home offsets (M206) and
    /// the offset of the active tool, as Marlin's soft end-stops. Only the axes with both a homing
    /// point and a size are set.
    pub fn get_logical_travel(&self) -> (TVector<Real>, TVector<Real>) {
        let offset = self.frame_offset();
        let size = self.get_machine_bounds();
        let (mut min, mut max) = (TVector::new(), TVector::new());
        Contract::DEFAULT_WORLD_ORIGIN_WU.foreach_values(|coord, home| {
            if let Some(len) = size.get_coord(coord) {
                let low = *home + offset.get_coord(coord).unwrap_or(hwa::math::ZERO);
                min.set_coord(coord, Some(low));
                max.set_coord(coord, Some(low + len));
            }
        });
        (min, max)
    }

    /// The logical position of a native (machine) position: shifted by the home offsets (M206)
    /// and the offset of the active tool (the position of its tip)
    pub fn logical_from_native(&self, native: &TVector<Real>) -> TVector<Real> {
        let offset = self.frame_offset();
        let mut point = *native;
        point.apply_values(|coord, v| Some(*v + offset.get_coord(coord).unwrap_or(hwa::math::ZERO)));
        point
    }

    /// The native (machine) position of a logical position: the inverse of
    /// [Self::logical_from_native]
    pub fn native_from_logical(&self, logical: &TVector<Real>) -> TVector<Real> {
        let offset = self.frame_offset();
        let mut point = *logical;
        point.apply_values(|coord, v| Some(*v - offset.get_coord(coord).unwrap_or(hwa::math::ZERO)));
        point
    }

    /// The logical safe homing point, where the homing (`G28`) samples Z: see
    /// [Self::get_native_safe_homing_point]
    pub fn get_safe_homing_point(&self) -> TVector<Real> {
        self.logical_from_native(&self.get_native_safe_homing_point())
    }

    /// The logical Z the nozzle is at when the probe (or the Z end-stop) triggers on the bed plane
    /// of the homing: `-probe_offset.z` above it
    pub fn get_logical_trigger_z(&self) -> Real {
        // Without a Z axis there is no bed plane: zero
        #[cfg(not(feature = "with-z-axis"))]
        return hwa::math::ZERO;
        #[cfg(feature = "with-z-axis")]
        let z = self.get_logical_homing_point().z.unwrap_or(hwa::math::ZERO);
        #[cfg(feature = "with-z-axis")]
        if cfg!(feature = "with-probe") {
            z - self.get_probe_offset().z.unwrap_or(hwa::math::ZERO)
        } else {
            z
        }
    }

    pub fn get_units_per_space_magnitude(&self) -> TVector<Real> {
        self.cfg.apply(|m| m.units_per_space_magnitude)
    }

    pub fn get_micro_steps(&self) -> TVector<u16> {
        self.cfg.apply(|m| m.micro_steps_per_axis)
    }

    pub fn get_micro_steps_as_vector(&self) -> TVector<Real> {
        self.get_micro_steps()
            .map_values(|_c, v| Some(Real::from_lit(v.into(), 0)))
    }

    pub fn get_steps_per_space_unit_as_vector(&self) -> TVector<Real> {
        self.get_units_per_space_magnitude() * self.get_micro_steps_as_vector()
    }

    pub fn get_flow_rate(&self) -> u16 {
        self.cfg.apply(|m| m.flow_rate)
    }

    pub fn get_speed_rate(&self) -> u16 {
        self.cfg.apply(|m| m.speed_rate)
    }

    /// Updates the max speed (space units/s) only for the given coordinates (M203)
    pub fn update_max_speed(&self, speed: &TVector<Real>) {
        self.cfg.apply_mut(|m| {
            m.max_speed_su.assign_if_set(CoordSel::all_axis(), speed);
        });
    }

    /// Updates the max acceleration (space units/s²) only for the given coordinates (M201)
    pub fn update_max_accel(&self, accel: &TVector<Real>) {
        self.cfg.apply_mut(|m| {
            m.max_accel_su.assign_if_set(CoordSel::all_axis(), accel);
        });
    }

    /// Updates the steps per space unit only for the given coordinates (M92).
    ///
    /// The value includes micro-stepping, so the full-step scale is derived from the current micro-steps.
    pub fn update_steps_per_space_unit(&self, steps: &TVector<Real>) {
        let micro_steps = self.get_micro_steps_as_vector();
        let units = steps.map(|coord, value| match value {
            Some(v) if v.is_defined_positive() => match micro_steps.get_coord(coord) {
                Some(ms) if ms.is_defined_positive() => Some(*v / ms),
                _ => None,
            },
            _ => None,
        });
        self.update_units_per_space_magnitude(&units);
    }

    /// Updates the full steps per space unit (the motors' steps, without the micro-steps) only for
    /// the given, positive coordinates. What the settings store keeps: a firmware built with other
    /// micro-steps keeps the distances
    pub fn update_units_per_space_magnitude(&self, units: &TVector<Real>) {
        let units = units.map_values(|_, v| v.is_defined_positive().then_some(v));
        self.cfg.apply_mut(|m| {
            m.units_per_space_magnitude
                .assign_if_set(CoordSel::all_axis(), &units);
        });
        self.compute_min_speed();
    }

    /// Sets the acceleration limit (space units/s² along the path) for extruding moves (M204 P/S)
    pub fn set_print_accel(&self, accel: Option<Real>) {
        self.cfg.apply_mut(|m| m.print_accel_su = accel);
    }

    /// Sets the acceleration limit (space units/s² along the path) for travel moves (M204 T/S)
    pub fn set_travel_accel(&self, accel: Option<Real>) {
        self.cfg.apply_mut(|m| m.travel_accel_su = accel);
    }

    pub fn get_print_accel(&self) -> Option<Real> {
        self.cfg.apply(|m| m.print_accel_su)
    }

    pub fn get_travel_accel(&self) -> Option<Real> {
        self.cfg.apply(|m| m.travel_accel_su)
    }

    /// The run current (mA RMS) of the Trinamic driver of each axis (`M907`); an axis without one
    /// keeps the current set by the `VREF` pin of its driver. Defaults:
    /// [Contract::TRINAMIC_RUN_CURRENT_MA]
    #[cfg(feature = "with-trinamic")]
    pub fn get_motor_current_ma(&self) -> TVector<u16> {
        self.cfg.apply(|m| m.motor_current_ma)
    }

    /// Sets the run current (mA RMS) of the axes given (see [Self::get_motor_current_ma]). Applied
    /// to the drivers by the caller (`M907`), or at their next configuration
    #[cfg(feature = "with-trinamic")]
    pub fn update_motor_current_ma(&self, currents: &TVector<u16>) {
        self.cfg.apply_mut(|m| {
            m.motor_current_ma.assign_if_set(CoordSel::all_axis(), currents);
        });
    }

    /// Sets the acceleration limit (space units/s²) of the extruder-only moves: retractions and
    /// recoveries, `G10`/`G11` included (M204 R, Marlin's retract acceleration)
    pub fn set_retract_accel(&self, accel: Option<Real>) {
        self.cfg.apply_mut(|m| m.retract_accel_su = accel);
    }

    pub fn get_retract_accel(&self) -> Option<Real> {
        self.cfg.apply(|m| m.retract_accel_su)
    }

    /// Firmware retraction settings (M207/M208)
    #[cfg(feature = "with-firmware-retraction")]
    pub fn get_retraction(&self) -> RetractionConfig {
        self.cfg.apply(|m| m.retraction)
    }

    #[cfg(feature = "with-firmware-retraction")]
    pub fn set_retraction(&self, retraction: RetractionConfig) {
        self.cfg.apply_mut(|m| m.retraction = retraction);
    }

    /// Volumetric extrusion settings (M200)
    #[cfg(feature = "with-volumetric-extrusion")]
    pub fn get_volumetric(&self) -> VolumetricConfig {
        self.cfg.apply(|m| m.volumetric)
    }

    #[cfg(feature = "with-volumetric-extrusion")]
    pub fn set_volumetric(&self, volumetric: VolumetricConfig) {
        self.cfg.apply_mut(|m| m.volumetric = volumetric);
    }

    /// The factor from the E words of the moves to the filament length to feed: the M221 flow
    /// percentage and, with volumetric extrusion (M200), the inverse of the filament
    /// cross-section (E words are volumes). Marlin's `e_factor`
    /// The pressure advance factor `K` (seconds): the extruder leads its nominal position by `K`
    /// times its speed (`M900 K`). Zero disables it
    #[cfg(feature = "with-pressure-advance")]
    pub fn get_pressure_advance(&self) -> Real {
        self.cfg.apply(|m| m.pressure_advance_k)
    }

    #[cfg(feature = "with-pressure-advance")]
    pub fn set_pressure_advance(&self, k: Real) {
        self.cfg.apply_mut(|m| m.pressure_advance_k = k);
    }

    /// The input shapers of X and Y (`M593`), applied from the next stop
    #[cfg(feature = "with-input-shaping")]
    pub fn get_input_shaping(&self) -> [crate::motion::ShaperConfig; 2] {
        self.cfg.apply(|m| m.input_shaping)
    }

    #[cfg(feature = "with-input-shaping")]
    pub fn set_input_shaping(&self, shapers: [crate::motion::ShaperConfig; 2]) {
        self.cfg.apply_mut(|m| m.input_shaping = shapers);
    }

    pub fn get_e_factor(&self) -> Real {
        #[cfg(feature = "with-volumetric-extrusion")]
        {
            self.get_flow_rate_as_real() * self.get_volumetric().volumetric_multiplier()
        }
        #[cfg(not(feature = "with-volumetric-extrusion"))]
        {
            self.get_flow_rate_as_real()
        }
    }

    pub fn get_flow_rate_as_real(&self) -> Real {
        Real::new(self.get_flow_rate() as i64, 0) / hwa::math::ONE_HUNDRED
    }

    pub fn get_speed_rate_as_real(&self) -> Real {
        Real::new(self.get_speed_rate() as i64, 0) / hwa::math::ONE_HUNDRED
    }

    pub fn get_default_travel_speed(&self) -> Real {
        self.cfg.apply(|m| m.default_travel_speed)
    }

    /// Largest instantaneous velocity change at a junction (`space_units`/s, `0`: unlimited),
    /// see [Contract::DEFAULT_CORNER_SPEED_CHANGE_PS]
    pub fn set_corner_speed_change(&self, dv: Real) {
        let dv = dv.max(hwa::math::ZERO);
        self.cfg.apply_mut(|m| m.corner_speed_change_su_s = dv);
        hwa::info!(
            "[MotionConfig:UserConf] Corner speed change set to {:?} {}/s",
            dv,
            Contract::SPACE_UNIT_MAGNITUDE
        );
    }

    pub fn get_corner_speed_change(&self) -> Real {
        self.cfg.apply(|m| m.corner_speed_change_su_s)
    }

    pub fn get_min_speed(&self) -> TVector<Real> {
        self.cfg.apply(|m| m.min_speed_su)
    }

    pub fn get_max_speed(&self) -> TVector<Real> {
        self.cfg.apply(|m| m.max_speed_su)
    }

    pub fn get_max_feed_rate(&self) -> TVector<Real> {
        self.cfg.apply(|m| m.max_feed_rate_su)
    }

    pub fn get_max_accel(&self) -> TVector<Real> {
        self.cfg.apply(|m| m.max_accel_su)
    }

    pub fn get_max_jerk(&self) -> TVector<Real> {
        self.cfg.apply(|m| m.max_jerk_su)
    }

    pub fn get_machine_bounds(&self) -> TVector<Real> {
        self.cfg.apply(|m| m.world_size_wu)
    }

    /// Applies the machine defaults from the [Contract] (boot and M502)
    pub fn apply_defaults(&self) {
        self.set_max_speed(Contract::DEFAULT_MAX_SPEED_PS);
        self.set_max_accel(Contract::DEFAULT_MAX_ACCEL_PS);
        self.set_max_jerk(Contract::DEFAULT_MAX_JERK_PS);
        self.set_default_travel_speed(Contract::DEFAULT_TRAVEL_SPEED_PS);
        self.set_corner_speed_change(Contract::DEFAULT_CORNER_SPEED_CHANGE_PS);
        self.set_space_units_per_world_unit(Contract::DEFAULT_UNITS_PER_WU);
        self.set_micro_steps_per_axis(Contract::DEFAULT_MICRO_STEPS_PER_AXIS);
        self.set_world_center(Contract::DEFAULT_WORLD_CENTER_FU);
        self.set_world_size(Contract::DEFAULT_WORLD_SIZE_FU);
        // The offset of the active tool is not a setting: the tool stays selected (see the tool
        // change of the G-code processor, which follows a new laser/spindle offset)
        #[cfg(laser_spindle_tool)]
        self.cfg.apply_mut(|m| {
            m.laser_spindle_offset_fu = TVector::new_with_coord(CoordSel::motion_relevant_axis(), Some(hwa::math::ZERO))
        });
        #[cfg(laser_spindle_tool)]
        self.update_laser_spindle_offset(&Contract::DEFAULT_LASER_SPINDLE_OFFSET_FU);
        self.set_probe_offset(Contract::DEFAULT_PROBE_OFFSET_FU);
        self.cfg.apply_mut(|m| {
            m.home_offset_fu = TVector::new_with_coord(CoordSel::motion_relevant_axis(), Some(hwa::math::ZERO))
        });
        self.update_home_offset(&Contract::DEFAULT_HOME_OFFSET_FU);
        self.set_flow_rate(100);
        self.set_speed_rate(100);
        self.set_print_accel(None);
        self.set_travel_accel(None);
        self.set_retract_accel(None);
        #[cfg(feature = "with-trinamic")]
        self.cfg.apply_mut(|m| m.motor_current_ma = Contract::TRINAMIC_RUN_CURRENT_MA);
        #[cfg(feature = "with-firmware-retraction")]
        self.set_retraction(RetractionConfig::defaults());
        #[cfg(feature = "with-volumetric-extrusion")]
        self.set_volumetric(VolumetricConfig::defaults());
        #[cfg(feature = "with-pressure-advance")]
        self.set_pressure_advance(Real::from_f32(DEFAULT_PRESSURE_ADVANCE_K));
        #[cfg(feature = "with-input-shaping")]
        self.set_input_shaping([
            default_shaper(DEFAULT_INPUT_SHAPING_FREQ_X, DEFAULT_INPUT_SHAPING_DAMPING_X),
            default_shaper(DEFAULT_INPUT_SHAPING_FREQ_Y, DEFAULT_INPUT_SHAPING_DAMPING_Y),
        ]);
        // Compute min speed. Really useful because of discretion effects
        self.compute_min_speed();
    }

    pub fn compute_min_speed(&self) {
        let one_sample_period = Real::new(
            hwa::Contract::MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY.into(),
            0,
        )
        .recip();
        let one_step_period =
            Real::new(hwa::Contract::STEP_PLANNER_CLOCK_FREQUENCY.into(), 0).recip();
        let sample_rate = one_step_period / one_sample_period;
        let dt = TVector::new_with_coord(CoordSel::all_axis(), Some(one_step_period));
        let one_step_space_displacement = TVector::one()
            / self.get_micro_steps_as_vector()
            / self.get_units_per_space_magnitude();
        // v_max is calculated as the velocity doing one step at stepping frequency
        let v_max = if hwa::Contract::CLAMP_MAX_FEED_RATE {
            one_step_space_displacement / dt
        } else {
            TVector::new()
        };

        let v_min = if hwa::Contract::CLAMP_MIN_SPEED {
            (one_step_space_displacement / (dt * hwa::math::HALF)) * sample_rate
        } else {
            TVector::new()
        };

        hwa::info!(
            "[MotionConfig:MCUConf] `SegmentSampling`: {} Hz ({} us period)",
            Contract::MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY,
            crate::tasks::task_stepper::STEPPER_PLANNER_MICROSEGMENT_PERIOD_US,
        );
        hwa::info!(
            "[MotionConfig:MCUConf] `MicroSegmentInterpolation`: {} Hz ({} us period)",
            Contract::STEP_PLANNER_CLOCK_FREQUENCY,
            crate::tasks::task_stepper::STEPPER_PLANNER_CLOCK_PERIOD_US,
        );
        hwa::info!(
            "[MotionConfig:ComputedConf] Precision (1 step space width) is space: {:?} {}",
            one_step_space_displacement,
            Contract::SPACE_UNIT_MAGNITUDE
        );
        if hwa::Contract::CLAMP_MIN_SPEED {
            hwa::info!(
                "[MotionConfig:ComputedConf] Min speed (1 step at center of `SegmentSampling`) is space: {:?} {}/s",
                v_min,
                Contract::SPACE_UNIT_MAGNITUDE
            );
        } else {
            hwa::info!(
                "[MotionConfig:ComputedConf] Min speed (1 step at half `SegmentSampling`) is UNSET"
            );
        }
        if hwa::Contract::CLAMP_MAX_FEED_RATE {
            hwa::info!(
                "[MotionConfig:ComputedConf] Max feed rate (1 step per `MicroSegmentInterpolation`) is space: {:?} {}/s",
                v_max,
                Contract::SPACE_UNIT_MAGNITUDE
            );
        } else {
            hwa::info!(
                "[MotionConfig:ComputedConf] Max feed rate (1 step per `MicroSegmentInterpolation`) is UNSET"
            );
        }

        // The step plan executor does at most one step per tick and axis: whatever the planner
        // plans faster is executed at that speed (the motion takes longer than planned)
        let v_clock = one_step_space_displacement / dt;
        let max_speed = self.get_max_speed();
        let mut _clock_limited = false;
        max_speed.foreach_values(|coord, v| {
            if let Some(limit) = v_clock.get_coord(coord) {
                _clock_limited |= limit < *v;
            }
        });
        if _clock_limited {
            hwa::warn!(
                "[MotionConfig:ComputedConf] The step planner clock ({} Hz, one step per tick) limits the speed to {:?} {}/s, below the max speed {:?} {}/s: raise STEP_PLANNER_CLOCK_FREQUENCY",
                Contract::STEP_PLANNER_CLOCK_FREQUENCY,
                v_clock,
                Contract::SPACE_UNIT_MAGNITUDE,
                max_speed,
                Contract::SPACE_UNIT_MAGNITUDE
            );
        }

        self.cfg.apply_mut(|m| {
            m.min_speed_su = v_min;
            m.max_feed_rate_su = v_max;
        })
    }
}

impl Clone for MotionConfig {
    fn clone(&self) -> Self {
        MotionConfig::new(self.cfg.clone())
    }
}

/// Motion parameters.
///
/// This structure holds the motion configuration parameters.
/// It includes maximum acceleration, speed, jerk, travel speed, units per space magnitude,
/// machine bounds, micro-stepping values, flow rate, and speed rate.
///
/// # Fields
///
/// * `min_speed_su` - A `TVector` representing the minimum speed for the motion in `space_units`/s that discrete a single step does
/// * `max_speed_su` - A `TVector` representing the maximum speed for the motion in `space_units`/s that the hardware can provide
/// * `max_accel_su` - A `TVector` representing the maximum acceleration for the motion in `space_units`/s^2
/// * `max_jerk_su` - A `TVector` representing the maximum jerk for the motion in `space_units`/s^3
/// * `default_travel_speed` - The default travel speed in `space_units`/s.
/// * `units_per_space_magnitude` - A `TVector` representing the scale of `space_unit` by `space_magnitude`, not considering micro-stepping.
/// * `micro_steps_per_axis` - A `TVector` representing the micro-stepping scale for each axis.
/// * `world_center_fu` - A `TVector` representing the machine's world center.
/// * `world_size_wu` - A `TVector` representing the machine's world size.
/// * `tool_offset_fu` - The offset of the active tool from the nozzle (the laser/spindle of an FDM machine, `T<NUM_EXTRUDERS>`): it shifts the logical frame along with the home offsets
/// * `probe_offset_fu` - The tool to probe offset in world units: the probe position relative to the nozzle tip (M851)
/// * `flow_rate` - The flow rate for the motion, represented as a percentage.
/// * `speed_rate` - The speed rate for the motion, represented as a percentage.
pub struct MotionConfigContent {
    /// The minimum speed for the motion in `space_units`/s
    /// Computed as one single step by [Contract::MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY] period
    min_speed_su: TVector<Real>,
    /// The maximum feed rate in `space_units`/s that the hardware can provide
    /// Computed as a constant steping at [Contract::STEP_PLANNER_CLOCK_FREQUENCY] period
    max_feed_rate_su: TVector<Real>,

    /// The maximum speed for the motion in `space_units`/s
    max_speed_su: TVector<Real>,
    /// The maximum acceleration for the motion in `space_units`/s^2
    max_accel_su: TVector<Real>,
    /// The maximum jerk for the motion in `space_units`/s^3
    max_jerk_su: TVector<Real>,

    /// The default travel speed in `space_units`/s.
    default_travel_speed: Real,

    /// Largest instantaneous velocity change at a junction in `space_units`/s (`0`: unlimited)
    corner_speed_change_su_s: Real,

    /// The scale of `space_unit` by `space_magnitude`, not considering micro-stepping
    units_per_space_magnitude: TVector<Real>,
    /// The micro-stepping scale for each axis
    micro_steps_per_axis: TVector<u16>,

    /// The machine's world center
    world_center_fu: TVector<Real>,
    /// the machine's world size
    world_size_wu: TVector<Real>,

    /// The offset of the active tool from the nozzle tip (zero for a nozzle): it shifts the
    /// logical frame along with the home offsets
    tool_offset_fu: TVector<Real>,
    /// The laser/spindle tool offset (M218): its tip relative to the probe (the nozzle tip without
    /// a probe)
    #[cfg(laser_spindle_tool)]
    laser_spindle_offset_fu: TVector<Real>,
    /// The tool to probe offset (M851): the probe position relative to the nozzle tip
    probe_offset_fu: TVector<Real>,
    /// The home offsets (M206): logical position = native position + offset
    home_offset_fu: TVector<Real>,

    /// The flow rate for the motion, represented as a percentage (M221: up to 999, as Marlin).
    flow_rate: u16,
    /// The speed rate for the motion, represented as a percentage (M220: up to 999, as Marlin).
    pub speed_rate: u16,

    /// Acceleration limit along the path for extruding moves (M204 P)
    print_accel_su: Option<Real>,
    /// Acceleration limit along the path for travel moves (M204 T)
    travel_accel_su: Option<Real>,
    /// Acceleration limit of the extruder-only moves (M204 R)
    retract_accel_su: Option<Real>,

    /// Run current (mA RMS) of the Trinamic drivers (M907)
    #[cfg(feature = "with-trinamic")]
    motor_current_ma: TVector<u16>,

    /// Firmware retraction settings
    #[cfg(feature = "with-firmware-retraction")]
    retraction: RetractionConfig,

    /// Volumetric extrusion settings (M200)
    #[cfg(feature = "with-volumetric-extrusion")]
    volumetric: VolumetricConfig,

    #[cfg(feature = "with-pressure-advance")]
    pressure_advance_k: Real,

    #[cfg(feature = "with-input-shaping")]
    input_shaping: [crate::motion::ShaperConfig; 2],
}

/// The firmware retraction (`G10`) length (mm of filament, `M207 S`) restored by `M502`, as
/// Marlin's `RETRACT_LENGTH`. A Bowden needs 3-6 mm, a direct drive 0.5-1.5 mm: calibrate it with
/// the retraction test of Printhor Studio
#[cfg(feature = "with-firmware-retraction")]
#[const_env::env_item("DEFAULT_RETRACT_LENGTH_MM")]
const DEFAULT_RETRACT_LENGTH_MM: f32 = 3.0;

/// The speed (mm/s of filament, `M207 F` in mm/min) of the firmware retraction, as Marlin's
/// `RETRACT_FEEDRATE`
#[cfg(feature = "with-firmware-retraction")]
#[const_env::env_item("DEFAULT_RETRACT_SPEED_PS")]
const DEFAULT_RETRACT_SPEED_PS: f32 = 45.0;

/// The Z lift (mm) of the firmware retraction (`M207 Z`), as Marlin's `RETRACT_ZRAISE`: 0, none
#[cfg(feature = "with-firmware-retraction")]
#[const_env::env_item("DEFAULT_RETRACT_Z_HOP_MM")]
const DEFAULT_RETRACT_Z_HOP_MM: f32 = 0.0;

/// The extra length (mm of filament) of the recover (`G11`, `M208 S`), as Marlin's
/// `RETRACT_RECOVER_LENGTH`: it makes up for the oozing during the travel (negative: less)
#[cfg(feature = "with-firmware-retraction")]
#[const_env::env_item("DEFAULT_RECOVER_EXTRA_MM")]
const DEFAULT_RECOVER_EXTRA_MM: f32 = 0.0;

/// The speed (mm/s of filament, `M208 F` in mm/min) of the recover (`G11`), as Marlin's
/// `RETRACT_RECOVER_FEEDRATE`
#[cfg(feature = "with-firmware-retraction")]
#[const_env::env_item("DEFAULT_RECOVER_SPEED_PS")]
const DEFAULT_RECOVER_SPEED_PS: f32 = 25.0;

/// Firmware retraction settings (G10/G11, M207/M208)
#[cfg(feature = "with-firmware-retraction")]
#[derive(Clone, Copy, Debug)]
pub struct RetractionConfig {
    /// Retract length in world units
    pub length: Real,
    /// Retract feed rate in world units/s
    pub feed_rate: Real,
    /// Z lift on retraction in world units
    pub z_hop: Real,
    /// Extra length added on recover in world units
    pub recover_extra: Real,
    /// Recover feed rate in world units/s
    pub recover_feed_rate: Real,
}

#[cfg(feature = "with-firmware-retraction")]
impl RetractionConfig {
    pub const fn new() -> Self {
        Self {
            length: hwa::math::ZERO,
            feed_rate: hwa::math::ONE,
            z_hop: hwa::math::ZERO,
            recover_extra: hwa::math::ZERO,
            recover_feed_rate: hwa::math::ONE,
        }
    }

    /// The build defaults (`DEFAULT_RETRACT_*`, `DEFAULT_RECOVER_*`): 3 mm at 45 mm/s, recovered
    /// at 25 mm/s, without Z lift unless set
    pub fn defaults() -> Self {
        let positive = |v: f32, fallback: Real| match v > 0.0 {
            true => Real::from_f32(v),
            false => fallback,
        };
        Self {
            length: Real::from_f32(DEFAULT_RETRACT_LENGTH_MM.abs()),
            feed_rate: positive(DEFAULT_RETRACT_SPEED_PS, Real::from_lit(45, 0)),
            z_hop: Real::from_f32(DEFAULT_RETRACT_Z_HOP_MM.abs()),
            recover_extra: Real::from_f32(DEFAULT_RECOVER_EXTRA_MM),
            recover_feed_rate: positive(DEFAULT_RECOVER_SPEED_PS, Real::from_lit(25, 0)),
        }
    }
}

/// Nominal filament diameter (world units) of the volumetric extrusion until `M200 D` sets it
/// (Marlin's `DEFAULT_NOMINAL_FILAMENT_DIA`). Overridable at build time
#[cfg(feature = "with-volumetric-extrusion")]
#[const_env::env_item("DEFAULT_FILAMENT_DIAMETER_MM")]
const DEFAULT_FILAMENT_DIAMETER_MM: f32 = 1.75;

/// The highest volumetric flow limit (world units³/s) that `M200 L` takes (Marlin's
/// `VOLUMETRIC_EXTRUDER_LIMIT_MAX`, 20 as its default). A larger `L` is refused (`?L value out of
/// range`): high flow hot ends melt more (a Volcano ~30 mm³/s). Overridable at build time
#[cfg(feature = "with-volumetric-extrusion")]
#[const_env::env_item("VOLUMETRIC_EXTRUDER_LIMIT_MAX")]
const VOLUMETRIC_EXTRUDER_LIMIT_MAX: u16 = 20;

/// The volumetric flow limit (world units³/s) at boot and after `M502` (Marlin's
/// `DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT`): the filament feed rate of the extruding moves is capped to
/// `limit / A`, the cross-section `A` of the filament (see [VolumetricConfig::limit]). `0`, the
/// default: unlimited. The maximum flow of the hot-end (Studio's "Maximum volumetric flow" test
/// finds it): a standard one melts ~10-15 mm³/s of PLA, a Volcano ~30. Up to
/// [VOLUMETRIC_EXTRUDER_LIMIT_MAX]. Overridable at build time; `M200 L` changes it and `M500`
/// stores it
#[cfg(feature = "with-volumetric-extrusion")]
#[const_env::env_item("DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT")]
const DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT: f32 = 0.0;

#[cfg(feature = "with-volumetric-extrusion")]
const _: () = assert!(
    DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT >= 0.0 && DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT <= VOLUMETRIC_EXTRUDER_LIMIT_MAX as f32,
    "DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT must be within 0 and VOLUMETRIC_EXTRUDER_LIMIT_MAX (M200 L would refuse it)"
);

/// The refusal of a larger `M200 L` (Marlin's message), with [VOLUMETRIC_EXTRUDER_LIMIT_MAX]:
/// written at compile time, a plain string at runtime
#[cfg(feature = "with-volumetric-extrusion")]
const LIMIT_REFUSAL_BYTES: ([u8; 38], usize) = {
    const HEAD: &[u8] = b"echo:?L value out of range (0-";
    const TAIL: &[u8] = b").\n";
    let mut line = [0u8; 38];
    let mut n = 0;
    while n < HEAD.len() {
        line[n] = HEAD[n];
        n += 1;
    }
    // The digits of the maximum (at most 5), from the most significant one
    let mut divisor = 10_000;
    while divisor > 1 && VOLUMETRIC_EXTRUDER_LIMIT_MAX / divisor == 0 {
        divisor /= 10;
    }
    while divisor > 0 {
        line[n] = b'0' + (VOLUMETRIC_EXTRUDER_LIMIT_MAX / divisor % 10) as u8;
        n += 1;
        divisor /= 10;
    }
    let mut i = 0;
    while i < TAIL.len() {
        line[n] = TAIL[i];
        n += 1;
        i += 1;
    }
    (line, n)
};

/// The default pressure advance factor `K` (seconds, `M900 K`, restored by `M502`): 0.5 s, the
/// middle of the usual Bowden range (0.3-1 s; direct drives need 0.02-0.1 s: build with
/// `DEFAULT_PRESSURE_ADVANCE_K`, or set it with `M900`/`M572` and store it with `M500`). Higher
/// values make the extruder retract at every braking (see `motion::pressure_advance`)
#[cfg(feature = "with-pressure-advance")]
#[const_env::env_item("DEFAULT_PRESSURE_ADVANCE_K")]
const DEFAULT_PRESSURE_ADVANCE_K: f32 = 0.5;

/// The default input shapers (`M593`, restored by `M502`): the one `s_plot` tunes on `pen-test.gcode`
/// with the motion of the SKR Mini E3 V3 (`skr_mini_e3_v3_fdm`), on its frame model (Ender-3 like:
/// 40 Hz, damping 0.15, Marlin's defaults): resonance identified at 40.01 Hz and damping 0.150, ZVD
/// chosen by Klipper's score (0.7% of vibration left over ±10% of the frequency, ZV 7.4%). Marlin's
/// are ZV, 40 Hz, 0.15. A frequency of 0 disables the shaper of that axis; the type is `M593 T`
/// (0 ZV, 1 EI, 2 MZV, 3 ZVD)
#[cfg(feature = "with-input-shaping")]
#[const_env::env_item("DEFAULT_INPUT_SHAPING_TYPE")]
const DEFAULT_INPUT_SHAPING_TYPE: u8 = 3;
#[cfg(feature = "with-input-shaping")]
#[const_env::env_item("DEFAULT_INPUT_SHAPING_FREQ_X")]
const DEFAULT_INPUT_SHAPING_FREQ_X: f32 = 40.01;
#[cfg(feature = "with-input-shaping")]
#[const_env::env_item("DEFAULT_INPUT_SHAPING_FREQ_Y")]
const DEFAULT_INPUT_SHAPING_FREQ_Y: f32 = 40.01;
#[cfg(feature = "with-input-shaping")]
#[const_env::env_item("DEFAULT_INPUT_SHAPING_DAMPING_X")]
const DEFAULT_INPUT_SHAPING_DAMPING_X: f32 = 0.15;
#[cfg(feature = "with-input-shaping")]
#[const_env::env_item("DEFAULT_INPUT_SHAPING_DAMPING_Y")]
const DEFAULT_INPUT_SHAPING_DAMPING_Y: f32 = 0.15;

#[cfg(feature = "with-input-shaping")]
fn default_shaper(frequency: f32, damping: f32) -> crate::motion::ShaperConfig {
    crate::motion::ShaperConfig {
        kind: crate::motion::ShaperKind::from_index(DEFAULT_INPUT_SHAPING_TYPE as i32)
            .unwrap_or(crate::motion::ShaperKind::Zv),
        frequency: Real::from_f32(frequency),
        damping: Real::from_f32(damping),
    }
}

/// Volumetric extrusion settings (M200, feature `with-volumetric-extrusion`), as Marlin's
/// `VOLUMETRIC_EXTRUSION` with `VOLUMETRIC_DEFAULT_ON`: enabled at boot and by `M502`, with the
/// nominal diameter ([DEFAULT_FILAMENT_DIAMETER_MM]). The slicers that write volumetric `E`
/// (PrusaSlicer's `use_volumetric_e`) do not write `M200`. Disabled (`M200 D0` or `M200 S0`), the
/// E words are filament lengths. A setting stored with `M500` prevails at boot.
///
/// Enabled, the E words are volumes (world units³) and the extruder feeds `E / A` of filament,
/// `A` being the cross-section of the filament (the M221 flow percentage still applies). The
/// logical extruder position (G92 E, M114) stays in the units of the E words. The firmware
/// retraction (G10/G11) is a filament length in both modes.
#[cfg(feature = "with-volumetric-extrusion")]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VolumetricConfig {
    /// The E words are volumes
    pub enabled: bool,
    /// Filament diameter (world units). Zero: no conversion, even when enabled
    pub diameter: Real,
    /// Max volumetric flow (world units³/s) of the extruding moves, `0`: unlimited (Marlin's
    /// `VOLUMETRIC_EXTRUDER_LIMIT`, `M200 L`). It applies in both modes
    pub limit: Real,
}

#[cfg(feature = "with-volumetric-extrusion")]
impl VolumetricConfig {
    /// Disabled, without a diameter and no flow limit (until [Self::defaults] are applied)
    pub const fn new() -> Self {
        Self {
            enabled: false,
            diameter: hwa::math::ZERO,
            limit: hwa::math::ZERO,
        }
    }

    /// The defaults (`M502`, Marlin's with `VOLUMETRIC_DEFAULT_ON`): enabled, the nominal diameter
    /// and the default flow limit ([DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT], unlimited unless built
    /// with one)
    pub fn defaults() -> Self {
        Self {
            enabled: true,
            diameter: Real::from_f32(DEFAULT_FILAMENT_DIAMETER_MM),
            limit: Real::from_f32(DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT),
        }
    }

    /// The highest flow limit `M200 L` takes ([VOLUMETRIC_EXTRUDER_LIMIT_MAX])
    pub const LIMIT_MAX: u16 = VOLUMETRIC_EXTRUDER_LIMIT_MAX;

    /// Whether `M200 L` takes `limit`: from 0 (unlimited) to [Self::LIMIT_MAX]
    pub fn accepts_limit(limit: Real) -> bool {
        limit >= hwa::math::ZERO && limit <= Real::from_lit(Self::LIMIT_MAX as i64, 0)
    }

    /// The reply to a larger `M200 L`: `echo:?L value out of range (0-<LIMIT_MAX>).`
    pub const LIMIT_REFUSAL: &'static str = match core::str::from_utf8(LIMIT_REFUSAL_BYTES.0.split_at(LIMIT_REFUSAL_BYTES.1).0) {
        Ok(line) => line,
        Err(_) => "echo:?L value out of range.\n",
    };

    /// Cross-section of the filament (world units²), `None` without a diameter
    pub fn area(&self) -> Option<Real> {
        self.diameter.is_defined_positive().then(|| {
            let radius = self.diameter * hwa::math::HALF;
            hwa::math::PI * radius * radius
        })
    }

    /// From the E words to filament length: `1 / A` when enabled (with a diameter), `1` otherwise
    pub fn volumetric_multiplier(&self) -> Real {
        match (self.enabled, self.area()) {
            (true, Some(area)) => area.recip(),
            _ => hwa::math::ONE,
        }
    }

    /// The max filament feed rate (world units/s) that the volumetric flow limit allows, `None`
    /// when unlimited
    pub fn max_filament_speed(&self) -> Option<Real> {
        match (self.limit.is_defined_positive(), self.area()) {
            (true, Some(area)) => Some(self.limit / area),
            _ => None,
        }
    }
}

impl MotionConfigContent {
    /// Creates a new `MotionConfig` instance with default values.
    /// See [MotionConfigContent]
    pub const fn new() -> Self {
        Self {
            min_speed_su: TVector::new_with_const_value(hwa::math::ZERO),
            max_feed_rate_su: TVector::new(),

            max_speed_su: TVector::new(),
            max_accel_su: TVector::new(),
            max_jerk_su: TVector::new(),

            default_travel_speed: hwa::math::ONE,
            corner_speed_change_su_s: hwa::math::ZERO,
            units_per_space_magnitude: TVector::new_with_const_value(hwa::math::ONE),
            micro_steps_per_axis: TVector::new_with_const_value(1),
            world_center_fu: TVector::new_with_const_value(hwa::math::ZERO),
            world_size_wu: TVector::new_with_const_value(hwa::math::ONE),

            tool_offset_fu: TVector::new_with_coord(CoordSel::motion_relevant_axis(), Some(hwa::math::ZERO)),
            #[cfg(laser_spindle_tool)]
            laser_spindle_offset_fu: TVector::new_with_coord(CoordSel::motion_relevant_axis(), Some(hwa::math::ZERO)),
            probe_offset_fu: TVector::new_with_const_value(hwa::math::ZERO),
            home_offset_fu: TVector::new_with_coord(CoordSel::motion_relevant_axis(), Some(hwa::math::ZERO)),

            flow_rate: 100,
            speed_rate: 100,

            print_accel_su: None,
            travel_accel_su: None,
            retract_accel_su: None,
            #[cfg(feature = "with-trinamic")]
            motor_current_ma: Contract::TRINAMIC_RUN_CURRENT_MA,

            #[cfg(feature = "with-firmware-retraction")]
            retraction: RetractionConfig::new(),

            #[cfg(feature = "with-volumetric-extrusion")]
            volumetric: VolumetricConfig::new(),

            #[cfg(feature = "with-pressure-advance")]
            pressure_advance_k: hwa::math::ZERO,

            #[cfg(feature = "with-input-shaping")]
            input_shaping: [crate::motion::ShaperConfig::disabled(); 2],
        }
    }
}

#[cfg(all(feature = "with-volumetric-extrusion", not(feature = "with-e-axis")))]
compile_error!("feature `with-volumetric-extrusion` requires `with-e-axis`");
