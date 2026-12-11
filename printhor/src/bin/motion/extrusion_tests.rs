//! FDM extrusion, planned and executed: unit tests of the motion planner and of the execution of
//! its segments, driven by G-code sequences (ironing, bridging).
//!
//! The sequence is planned by the motion planner (its queue, [MotionQueue]: the planner without
//! the hardware) while a consumer executes the segments window by window as the stepper task does
//! (`tasks::task_stepper`): the deviation fix, the motion profile, the micro-segment interpolator,
//! the pressure advance, the motor position and the speed ratio of the windows. The look-ahead is
//! the one of a machine whose planner runs ahead of the motion (a full queue). The step executor
//! (the ISR) is not run: the extruder steps of every window are the ones the stepper task would
//! push, and the layer fan power the one the step executor would set when the window starts (the
//! same function: [controllers::dynamic_fan_thousandths]).
//!
//! What is checked, against what the sequence assumes (its own `E`, `F` and coordinates, not the
//! values of the planner):
//!
//! - The total: the extruder motor ends at the step closest to the filament of the `E` words.
//! - Per unit of time: at the end of every window, the filament extruded is the nominal extrusion
//!   (the `E` of each move along its path: what the slicer assumes at every instant), within the
//!   quantization of the motor. So the volume extruded over any interval of time is the assumed
//!   one within twice that bound. With pressure advance the motor leads the nominal extrusion by
//!   `K·ė`: the nozzle is modelled as the lag it compensates (`K·ė_out + e_out = e_motor`), and its
//!   output must follow the nominal extrusion.
//! - The layer fan in dynamic mode (`M106 D1`): its `M106` power is the minimum (over the moves
//!   that do not extrude, and once stopped), and over every window of a move that extrudes it
//!   rises linearly with the speed of the window, up to full power at the speed of its full power
//!   ([HwiContract::FAN_LAYER_FULL_POWER_SPEED_PS]).
use crate::hwa;
use crate::motion::{
    HybridMotionProfile, MicroSegmentInterpolator, MotionProfile, MotorPosition, SegmentSampler,
};
use crate::processing;
use crate::tasks::task_stepper::{STEPPER_PLANNER_CLOCK_PERIOD_US, STEPPER_PLANNER_MICROSEGMENT_PERIOD_US};
use hwa::controllers::{self, ExecPlan, MotionQueue, Segment, ToolActions};
use hwa::math::{self, CoordSel, Real, TVector};
use hwa::{CommChannel, HwiContract};
use std::cell::Cell;
use std::collections::VecDeque;
use std::vec::Vec;

/// Extruder steps per mm of filament: 50 full steps × 8 micro-steps
const E_STEPS_PER_MM: f64 = 400.0;
/// The largest deviation from the nominal extrusion with pressure advance (steps): half a step of
/// quantization, plus the lead built in two sampling windows at the start of an extrusion (the
/// motion never starts from a standstill, see `motion::PressureAdvance::begin`). Without it, half a
/// step
#[cfg(feature = "with-pressure-advance")]
const PA_BOUND: f64 = 0.75;
/// Filament diameter (mm) of the volumetric sequences (`M200 D1.75`)
const FILAMENT_DIAMETER: f64 = 1.75;

fn filament_area() -> f64 {
    core::f64::consts::PI / 4.0 * FILAMENT_DIAMETER * FILAMENT_DIAMETER
}

fn leak<T>(x: T) -> &'static T {
    Box::leak(Box::new(x))
}

//#region The machine

/// The planner of an FDM printer (the motion defaults of the plotting tools, see
/// `instrumentation::machinery`), at X0 Y0 Z0, and its event bus. Without statics: every test
/// has its own
async fn machine() -> (MotionQueue, hwa::types::EventBus) {
    type EventBusStrategy = <hwa::Contract as HwiContract>::EventBusMutexStrategy;
    let event_bus: hwa::types::EventBus = hwa::GenericEventBus::new(hwa::StaticAsyncController::new(
        EventBusStrategy::new(leak(hwa::AsyncMutex::new(hwa::EventBusChannelController::new(leak(
            hwa::EventBusPubSubType::new(),
        ))))),
    ));
    let defer_channel = hwa::types::DeferChannel::new(leak(hwa::DeferChannelChannelType::new()));
    let motion_config = controllers::MotionConfig::new(hwa::StaticSyncController::new(
        hwa::types::MotionConfigMutexStrategy::new(leak(hwa::SyncMutex::new(core::cell::RefCell::new(
            controllers::MotionConfigContent::new(),
        )))),
    ));
    let motion_status = controllers::MotionStatus::new(hwa::StaticSyncController::new(
        hwa::types::MotionStatusMutexStrategy::new(leak(hwa::SyncMutex::new(core::cell::RefCell::new(
            controllers::MotionStatusContent::new(),
        )))),
    ));
    let queue = MotionQueue::new_detached(defer_channel, motion_config, motion_status);

    let cfg = queue.motion_config();
    cfg.set_max_speed(hwa::make_vector_real!(x = 300.0, y = 300.0, z = 20.0, e = 100.0));
    cfg.set_max_accel(hwa::make_vector_real!(x = 3000.0, y = 3000.0, z = 500.0, e = 3000.0));
    cfg.set_max_jerk(hwa::make_vector_real!(x = 40000.0, y = 40000.0, z = 20000.0, e = 200000.0));
    cfg.set_corner_speed_change(Real::from_f32(7.0));
    cfg.set_default_travel_speed(Real::from_f32(150.0));
    // 80 steps/mm on X and Y, 400 on Z and E
    cfg.set_space_units_per_world_unit(hwa::make_vector_real!(x = 10.0, y = 10.0, z = 50.0, e = 50.0));
    cfg.set_micro_steps_per_axis(hwa::make_vector!(x = 8, y = 8, z = 8, e = 8));
    cfg.set_world_center(hwa::make_vector_real!(x = 105.0, y = 105.0, z = 105.0));
    cfg.set_world_size(hwa::make_vector_real!(x = 237.3, y = 223.0, z = 220.0));
    cfg.set_flow_rate(100);
    cfg.set_speed_rate(100);
    cfg.compute_min_speed();
    // At a known position (as homed)
    let position = controllers::Position::new_with_world_projection(&hwa::make_vector_real!(x = 0.0, y = 0.0, z = 0.0));
    queue.motion_status().update_last_planned_position(0, &position);
    queue.motion_status().update_current_position(0, &position);
    queue.start(&event_bus).await;
    (queue, event_bus)
}

//#endregion

//#region What the sequence assumes

/// What a move of the sequence assumes (from its own words, not from the planner)
#[derive(Clone, Copy)]
struct Assumed {
    /// Filament fed (mm): the `E` word, divided by the filament area when volumetric (`M200`)
    filament_mm: f64,
    /// Path length (mm)
    length_mm: f64,
    /// Programmed speed (mm/s): the modal `F` (`None`: a rapid, `G0`)
    feed_mm_s: Option<f64>,
    /// An arc (`G2`/`G3`), its radius (mm): planned as several segments (chords), each one
    /// extruding the share of the arc it spans
    arc: Option<f64>,
}

/// The length of the arc (`G2` clockwise, `G3` counter-clockwise) from `p0` to `p1` around `c`, in
/// the XY plane: the same start and end point is a full circle
fn arc_length(p0: (f64, f64), p1: (f64, f64), c: (f64, f64), clockwise: bool) -> f64 {
    let two_pi = 2.0 * core::f64::consts::PI;
    let (a0, a1) = ((p0.1 - c.1).atan2(p0.0 - c.0), (p1.1 - c.1).atan2(p1.0 - c.0));
    let sweep = match clockwise {
        true => a0 - a1,
        false => a1 - a0,
    }
    .rem_euclid(two_pi);
    let sweep = if sweep > 0.0 { sweep } else { two_pi };
    sweep * (p0.0 - c.0).hypot(p0.1 - c.1)
}

/// The moves of a sequence, per line (the line index is the order number of its G-code)
fn assumed_moves(gcode: &str) -> Vec<Option<Assumed>> {
    let (mut pos, mut feed, mut area, mut relative) = ([0.0f64; 4], 0.0f64, None::<f64>, false);
    let word = |line: &str, w: char| -> Option<f64> {
        line.split_whitespace()
            .find(|t| t.starts_with(w))
            .and_then(|t| t[1..].parse::<f64>().ok())
    };
    gcode
        .lines()
        .map(|raw| {
            let line = raw.split(';').next().unwrap_or("").trim();
            let code = line.split_whitespace().next().unwrap_or("");
            match code {
                "M83" => relative = true,
                "M82" => relative = false,
                "M200" => area = word(line, 'D').filter(|d| *d > 0.0).map(|d| core::f64::consts::PI / 4.0 * d * d),
                "G0" | "G1" | "G2" | "G3" => {
                    if let Some(f) = word(line, 'F') {
                        feed = f / 60.0;
                    }
                    let mut target = pos;
                    for (i, w) in ['X', 'Y', 'Z'].into_iter().enumerate() {
                        if let Some(v) = word(line, w) {
                            target[i] = v;
                        }
                    }
                    let e = word(line, 'E').map(|e| if relative { e } else { e - pos[3] }).unwrap_or(0.0);
                    target[3] = pos[3] + e;
                    // The I/J form of the arcs (as the slicers write them), in the XY plane (G17)
                    let (i, j) = (word(line, 'I').unwrap_or(0.0), word(line, 'J').unwrap_or(0.0));
                    let arc = matches!(code, "G2" | "G3").then(|| i.hypot(j));
                    let length_mm = match arc {
                        Some(_) => {
                            let center = (pos[0] + i, pos[1] + j);
                            let planar = arc_length((pos[0], pos[1]), (target[0], target[1]), center, code == "G2");
                            planar.hypot(target[2] - pos[2])
                        }
                        None => ((0..3).map(|i| (target[i] - pos[i]).powi(2)).sum::<f64>()).sqrt(),
                    };
                    pos = target;
                    return Some(Assumed {
                        filament_mm: e / area.unwrap_or(1.0),
                        length_mm,
                        feed_mm_s: (code != "G0").then_some(feed),
                        arc,
                    });
                }
                _ => {}
            }
            None
        })
        .collect()
}

//#endregion

//#region Planning and execution

/// A G-code line as a byte stream
struct Line(VecDeque<u8>);

impl async_gcode::ByteStream for Line {
    type Item = Result<u8, async_gcode::Error>;

    async fn next(&mut self) -> Option<Self::Item> {
        self.0.pop_front().map(Ok)
    }

    async fn recovery_check(&mut self) {}
}

/// A step window as executed
struct Window {
    /// The line of its move
    line: usize,
    /// Width (s)
    dt_s: f64,
    /// Mean path speed (mm/s, along the X/Y/Z path)
    v_mean: f64,
    /// Extruder motor position at its end (steps)
    e_motor: f64,
    /// Nominal extrusion at its end (steps): what the sequence assumes
    e_nominal: f64,
    /// The layer fan power the window sets in dynamic mode (thousandths of full power), `None`
    /// when not in dynamic mode
    fan: Option<u16>,
}

/// The execution of a sequence
struct Execution {
    windows: Vec<Window>,
    /// The layer fan power once stopped, in dynamic mode (thousandths of full power)
    fan_stopped: Option<u16>,
    /// What the sequence assumes, per line
    assumed: Vec<Option<Assumed>>,
}

impl Execution {
    /// The extruder motor position at the end (steps)
    fn e_motor_end(&self) -> f64 {
        self.windows.last().map_or(0.0, |w| w.e_motor)
    }

    /// The filament of the sequence (steps)
    fn e_assumed(&self) -> f64 {
        self.assumed.iter().flatten().map(|m| m.filament_mm).sum::<f64>() * E_STEPS_PER_MM
    }
}

/// The state the stepper task carries across the segments (see `tasks::task_stepper`)
struct Stepper {
    motor_position: MotorPosition,
    #[cfg(feature = "with-pressure-advance")]
    pressure_advance: crate::motion::PressureAdvance,
    #[cfg(not(feature = "with-pressure-advance"))]
    extruder_residue: Real,
    /// The tool actions delivered so far (as the step executor applies them)
    tools: ToolActions,
    /// The layer fan in dynamic mode, as delivered (see `task_stepper`)
    fan_dynamic: bool,
    e_motor: i64,
    e_nominal: f64,
    windows: Vec<Window>,
    /// The line of the segments executed last, the nominal extrusion when it started (steps) and
    /// its filament (steps): the segments of an arc (its chords) are executed one after another
    line: Option<(u32, f64, f64)>,
    /// Where the last segment ended (world units): the start of the chord of the next one
    world_end: TVector<Real>,
}

impl Stepper {
    fn new() -> Self {
        Self {
            motor_position: MotorPosition::new(),
            #[cfg(feature = "with-pressure-advance")]
            pressure_advance: crate::motion::PressureAdvance::new(),
            #[cfg(not(feature = "with-pressure-advance"))]
            extruder_residue: math::ZERO,
            tools: ToolActions::NONE,
            fan_dynamic: false,
            e_motor: 0,
            e_nominal: 0.0,
            windows: Vec::new(),
            line: None,
            // The machine starts at X0 Y0 Z0 (see `machine`)
            world_end: hwa::make_vector_real!(x = 0.0, y = 0.0, z = 0.0),
        }
    }

    /// The tool actions delivered after an entry (see `deliver_tools`)
    fn deliver(&mut self, tools: &ToolActions) {
        self.tools.merge(tools);
        if let Some(dynamic) = tools.fan_layer_dynamic {
            self.fan_dynamic = dynamic.is_on();
        }
    }

    /// The layer fan power of a window in dynamic mode, as the step executor sets it
    fn fan(&self, speed_ratio: u16) -> Option<u16> {
        controllers::dynamic_fan_thousandths(&self.tools, speed_ratio)
    }

    /// Executes a segment as the stepper task does (see `task_stepper`)
    fn execute(&mut self, queue: &MotionQueue, mut segment: Segment, order_num: u32, assumed: &Assumed) {
        let status = queue.motion_status();
        let cfg = queue.motion_config();
        let current = status.get_current_position();
        let position_offset = segment.src_pos - current.space_pos;
        let steps_per_su: TVector<Real> = cfg.get_units_per_space_magnitude() * cfg.get_micro_steps_as_vector();
        self.motor_position.sync(&current.space_pos, &steps_per_su);
        // The deviation: whole steps redirect the segment, the fraction goes to the interpolator
        let motion_axes = CoordSel::motion_relevant_axis();
        let mut whole_deviation = position_offset;
        let mut fraction_steps: TVector<Real> = TVector::new();
        position_offset.foreach_values(|coord, offset| {
            if let (true, Some(spu)) = (motion_axes.contains(coord), steps_per_su.get_coord(coord)) {
                if spu.is_defined_positive() {
                    let (whole, fraction) = crate::motion::split_start_deviation(*offset * spu);
                    whole_deviation.set_coord(coord, Some(if whole == math::ZERO { math::ZERO } else { whole / spu }));
                    fraction_steps.set_coord(coord, Some(fraction));
                }
            }
        });
        segment.fix_deviation(&whole_deviation);
        let start_offset_steps = segment.unit_vector_dir.map_values(|coord, dir| {
            let f = fraction_steps.get_coord(coord)?;
            Some(if dir < math::ZERO { -f } else { f })
        });
        let trajectory = HybridMotionProfile::compute(
            segment.displacement_su,
            segment.speed_enter_su_s,
            segment.speed_exit_su_s,
            #[cfg(feature = "with-motion-chaining")]
            segment.accel_enter_su_s,
            #[cfg(feature = "with-motion-chaining")]
            segment.accel_exit_su_s,
            &segment.constraints,
            false,
        )
        .unwrap_or_else(|_| panic!("order {order_num}: no motion profile"));

        let mut relevant_coords = CoordSel::empty();
        segment.unit_vector_dir.foreach_values(|coord, val| {
            relevant_coords.set(coord, !val.is_negligible());
        });
        #[cfg(feature = "with-pressure-advance")]
        let mut extruder_advance = self.pressure_advance.begin(
            segment.pressure_advance_k,
            &segment.unit_vector_dir,
            segment.displacement_su,
            steps_per_su.get_coord(CoordSel::E).unwrap_or(math::ZERO),
            trajectory.eval_velocity(math::ZERO),
            trajectory.eval_acceleration(math::ZERO),
            STEPPER_PLANNER_CLOCK_PERIOD_US,
            Real::from_lit(crate::tasks::task_stepper::PRESSURE_ADVANCE_BUILD_US as i64, 6),
        );
        #[cfg(feature = "with-pressure-advance")]
        let interpolated_coords = match extruder_advance.is_some() {
            true => relevant_coords.difference(CoordSel::E),
            false => relevant_coords,
        };
        #[cfg(not(feature = "with-pressure-advance"))]
        let interpolated_coords = relevant_coords;
        let extruder_dir = match interpolated_coords.contains(CoordSel::E) {
            true => segment.unit_vector_dir.get_coord(CoordSel::E),
            false => None,
        };
        #[cfg(feature = "with-pressure-advance")]
        let residue = self.pressure_advance.lead_steps();
        #[cfg(not(feature = "with-pressure-advance"))]
        let residue = self.extruder_residue;
        let start_offset_steps = match extruder_dir {
            Some(u) => start_offset_steps.with_coord(CoordSel::E, Some(if u < math::ZERO { residue } else { -residue })),
            None => start_offset_steps,
        };
        let mut interpolator = MicroSegmentInterpolator::new_with_start_offset(
            segment.unit_vector_dir.with_coord(interpolated_coords.complement(), None).abs(),
            segment.displacement_su,
            steps_per_su.with_coord(interpolated_coords.complement(), None),
            start_offset_steps,
        );
        let period_s = Real::from_lit(STEPPER_PLANNER_MICROSEGMENT_PERIOD_US as i64, 6).rdp(6);
        let mut sampler = SegmentSampler::new(&trajectory, period_s);
        let mut v_window_start = trajectory.eval_velocity(math::ZERO);
        // The fan speed ratio of the windows: in dynamic mode, along the moves that extrude
        let extruding = segment.unit_vector_dir.get_coord(CoordSel::E).is_some_and(|u| u > math::ZERO);
        let fan_scale = match self.fan_dynamic && extruding {
            true => controllers::fan_segment_scale(controllers::fan_speed_ratio_scale(), &segment.unit_vector_dir),
            false => None,
        };
        // A new line: the one before ends at its whole filament
        let filament_steps = assumed.filament_mm * E_STEPS_PER_MM;
        match self.line {
            Some((line, _, _)) if line == order_num => {}
            previous => {
                if let Some((_, start, filament)) = previous {
                    self.e_nominal = start + filament;
                }
                self.line = Some((order_num, self.e_nominal, filament_steps));
            }
        }
        // The path of the segment in the world: the whole move, or a chord of an arc. The world
        // position of an extruder-only segment may not carry X, Y and Z: the last known ones stay
        let mut world_end = self.world_end;
        for coord in [CoordSel::X, CoordSel::Y, CoordSel::Z] {
            if let Some(v) = segment.dest_world_pos.get_coord(coord) {
                world_end.set_coord(coord, Some(v));
            }
        }
        let delta = |coord: CoordSel| {
            (world_end.get_coord(coord).unwrap_or(math::ZERO) - self.world_end.get_coord(coord).unwrap_or(math::ZERO)).to_f64()
        };
        let (dx, dy, dz) = (delta(CoordSel::X), delta(CoordSel::Y), delta(CoordSel::Z));
        let chord_mm = (dx * dx + dy * dy + dz * dz).sqrt();
        self.world_end = world_end;
        let path_mm = match assumed.arc {
            Some(_) => chord_mm,
            None => assumed.length_mm,
        };
        // The planner moves along X, Y, Z and E together: the X/Y/Z path (the one of `F`) is that
        // fraction of it
        let displacement = segment.displacement_su.to_f64();
        let path_per_su = match displacement > 0.0 {
            true => path_mm / displacement,
            false => 0.0,
        };
        let e_nominal_start = self.e_nominal;
        // A chord of an arc: the share of the arc it spans (the sub-arc of its chord, `r·θ` with
        // `θ = 2·asin(c / 2r)`, along with its Z), as the planner gives the same filament to each
        // of its equal chords. Their lengths add up to slightly less than the arc's (`1 - θ²/24`):
        // the chord length would lag the nominal more the longer the chords (the chordal tolerance)
        let e_nominal_segment = match (assumed.arc, assumed.length_mm > 0.0) {
            (Some(r), true) if r > 0.0 => {
                let theta = 2.0 * (dx.hypot(dy) / (2.0 * r)).min(1.0).asin();
                filament_steps * (r * theta).hypot(dz) / assumed.length_mm
            }
            (Some(_), true) => filament_steps * chord_mm / assumed.length_mm,
            _ => filament_steps,
        };
        while let Some(s) = sampler.next() {
            let width_us = sampler.dt_us().max(1);
            let v_window_end = sampler.current_speed();
            let fan_speed_ratio =
                fan_scale.map_or(0, |scale| controllers::window_speed_ratio(scale, v_window_start, v_window_end));
            let has_more = interpolator
                .advance_to_with_velocity(
                    s,
                    Real::from_lit(width_us as i64, 0),
                    v_window_start,
                    v_window_end,
                    STEPPER_PLANNER_CLOCK_PERIOD_US,
                )
                .unwrap_or_else(|_| panic!("order {order_num}: window not advanced"));
            // The extruder steps of the window, signed: of the interpolator, or of the pressure
            // advance generator
            let e_interpolated = match extruder_dir {
                Some(u) => {
                    let n = i64::from(interpolator.delta.get_coord(CoordSel::E).unwrap_or(0));
                    if u < math::ZERO { -n } else { n }
                }
                None => 0,
            };
            #[cfg(feature = "with-pressure-advance")]
            let e_steps = match extruder_advance.as_mut() {
                Some(advance) => {
                    let mut multi_timer = *interpolator.state();
                    advance.advance(&mut multi_timer, s, v_window_end, sampler.current_acceleration(), width_us as u32);
                    let n = i64::from(advance.count);
                    if advance.forward() { n } else { -n }
                }
                None => e_interpolated,
            };
            #[cfg(not(feature = "with-pressure-advance"))]
            let e_steps = e_interpolated;
            self.e_motor += e_steps;
            let s_end = s.to_f64();
            self.windows.push(Window {
                line: order_num as usize,
                dt_s: width_us as f64 * 1.0e-6,
                v_mean: (v_window_start + v_window_end).to_f64() / 2.0 * path_per_su,
                e_motor: self.e_motor as f64,
                e_nominal: e_nominal_start + e_nominal_segment * (s_end / displacement).min(1.0),
                fan: self.fan(fan_speed_ratio),
            });
            v_window_start = v_window_end;
            if !has_more {
                break;
            }
        }
        // What the extruder carries to the next segment
        #[cfg(feature = "with-pressure-advance")]
        if let Some(advance) = extruder_advance.as_ref() {
            self.pressure_advance.end(advance);
        }
        if let Some(u) = extruder_dir {
            if let Some(ahead) = interpolator.deviation_steps(CoordSel::E, sampler.current_position()) {
                let residue = if u < math::ZERO { -ahead } else { ahead };
                #[cfg(feature = "with-pressure-advance")]
                self.pressure_advance.set_lead_steps(residue);
                #[cfg(not(feature = "with-pressure-advance"))]
                {
                    self.extruder_residue = residue;
                }
            }
        }
        self.e_nominal = e_nominal_start + e_nominal_segment;
        // The position the next segment starts from (the motion axes, from their steps)
        let next = self.motor_position.advance_along(&interpolator.advanced_steps(), &segment.unit_vector_dir);
        let mut position = current.clone();
        position.update_from_space_coordinates(&next);
        status.update_current_position(order_num, &position);
    }

    /// The motion stops (nothing queued behind): the extruder lead is released by an extruder-only
    /// window (see `release_pressure`)
    fn stop(&mut self, line: usize) {
        #[cfg(feature = "with-pressure-advance")]
        {
            let lead = self.pressure_advance.lead_steps();
            if let Some((_, forward)) = self
                .pressure_advance
                .release(STEPPER_PLANNER_MICROSEGMENT_PERIOD_US, STEPPER_PLANNER_CLOCK_PERIOD_US)
            {
                let n = (lead - self.pressure_advance.lead_steps()).to_f64().round() as i64;
                assert_eq!(forward, n < 0, "the release moves the motor back to its nominal position");
                self.e_motor -= n;
                self.windows.push(Window {
                    line,
                    dt_s: STEPPER_PLANNER_MICROSEGMENT_PERIOD_US as f64 * 1.0e-6,
                    v_mean: 0.0,
                    e_motor: self.e_motor as f64,
                    e_nominal: self.e_nominal,
                    fan: self.fan(0),
                });
            }
        }
        let _ = line;
    }
}

/// Plans `gcode` (its moves, and the codes that change the extrusion: `M82`/`M83`, `M200`, `M900`,
/// `M106`/`M107`, as the G-code processor does) while executing it, the planner running ahead of
/// the motion
async fn run(gcode: &str) -> Execution {
    let (queue, event_bus) = machine().await;
    let done = Cell::new(false);
    let producer = async {
        for (n, text) in gcode.lines().enumerate() {
            let order_num = n as u32;
            let mut parser = processing::GCodeLineParser::new(Line(format!("{text}\n").bytes().collect()));
            let value = match parser.next_gcode(CommChannel::Internal).await {
                Ok(gc) => gc.value,
                Err(processing::GCodeLineParserError::EOF) => continue,
                Err(_) => panic!("line {n}: not parsed: {text}"),
            };
            let cfg = queue.motion_config();
            match value {
                processing::GCodeValue::M82 => queue.motion_status().set_relative_extrusion(false),
                processing::GCodeValue::M83 => queue.motion_status().set_relative_extrusion(true),
                #[cfg(feature = "with-volumetric-extrusion")]
                processing::GCodeValue::M200(p) => {
                    let mut v = cfg.get_volumetric();
                    v.diameter = p.d.unwrap_or(math::ZERO);
                    v.enabled = v.diameter.is_defined_positive();
                    if let Some(limit) = p.l {
                        v.limit = limit;
                    }
                    cfg.set_volumetric(v);
                }
                #[cfg(feature = "with-pressure-advance")]
                processing::GCodeValue::M900(p) => cfg.set_pressure_advance(p.k.unwrap_or(math::ZERO)),
                processing::GCodeValue::M106(p) => {
                    let actions = processing::GCodeProcessor::fan_actions(&p)
                        .unwrap_or_else(|| panic!("line {n}: unknown fan"));
                    let _ = queue.schedule_tool_action(CommChannel::Internal, actions, &event_bus, order_num).await;
                }
                processing::GCodeValue::M107 => {
                    let actions = ToolActions { fan_layer: Some(0), ..ToolActions::NONE };
                    let _ = queue.schedule_tool_action(CommChannel::Internal, actions, &event_bus, order_num).await;
                }
                value @ (processing::GCodeValue::G0(_) | processing::GCodeValue::G1(_)) => {
                    let gc = processing::GCodeCmd::new(order_num, None, value);
                    if queue.plan(CommChannel::Internal, &gc, true, &event_bus).await.is_err() {
                        panic!("line {n}: not planned: {text}");
                    }
                }
                #[cfg(feature = "with-arcs")]
                value @ (processing::GCodeValue::G2(_) | processing::GCodeValue::G3(_)) => {
                    let gc = processing::GCodeCmd::new(order_num, None, value);
                    if queue.plan(CommChannel::Internal, &gc, true, &event_bus).await.is_err() {
                        panic!("line {n}: not planned: {text}");
                    }
                }
                _ => panic!("line {n}: not expected in the sequence: {text}"),
            }
        }
        done.set(true);
    };
    let assumed = assumed_moves(gcode);
    let consumer = async {
        let mut stepper = Stepper::new();
        let mut last_line = 0;
        loop {
            // As a machine whose planner runs ahead of the motion: a full queue
            while !done.get() && queue.num_queued().await + 1 < hwa::Contract::SEGMENT_QUEUE_SIZE {
                embassy_futures::yield_now().await;
            }
            if done.get() && queue.num_queued().await == 0 {
                break;
            }
            let consumed = match queue.next_plan(&event_bus).await {
                ExecPlan::Segment(segment, _, order_num) => {
                    let move_assumed = assumed[order_num as usize]
                        .unwrap_or_else(|| panic!("order {order_num}: not a move of the sequence"));
                    stepper.execute(&queue, segment, order_num, &move_assumed);
                    last_line = order_num as usize;
                    queue.consume_current_plan(&event_bus).await
                }
                ExecPlan::Tools(..) => queue.consume_current_plan(&event_bus).await,
                _ => panic!("not expected in the sequence: a dwell, a homing or a position set"),
            };
            if consumed.moves_left == 0 {
                stepper.stop(last_line);
            }
            if !consumed.tools.is_empty() {
                stepper.deliver(&consumed.tools);
            }
        }
        stepper
    };
    let ((), stepper) = embassy_futures::join::join(producer, consumer).await;
    Execution {
        fan_stopped: stepper.fan(0),
        windows: stepper.windows,
        assumed,
    }
}

//#endregion

//#region Checks

/// The total: the motor ends at the step closest to the filament of the sequence
fn check_total(x: &Execution) {
    let (motor, assumed) = (x.e_motor_end(), x.e_assumed());
    std::println!("  filament: {:.4} mm assumed, {:.4} mm extruded ({} steps)", assumed / E_STEPS_PER_MM, motor / E_STEPS_PER_MM, motor);
    assert!(
        (motor - assumed).abs() <= 0.5 + 1.0e-3,
        "the extruder ends at the step closest to the filament of the sequence: {motor} steps vs {assumed:.3}"
    );
}

/// Per unit of time: the filament at the nozzle at the end of every window, against the nominal
/// extrusion. With pressure advance `k` (s) the nozzle output lags the motor (`k·ė_out + e_out =
/// e_motor`, the motor linear within a window). Returns the largest deviation (steps), checked
/// within `bound`
fn check_per_time(x: &Execution, k: f64, bound: f64) -> f64 {
    let (mut out, mut motor_prev, mut worst, mut t) = (0.0f64, 0.0f64, 0.0f64, 0.0f64);
    let mut worst_at = (0.0, 0);
    for w in &x.windows {
        out = match k > 0.0 {
            true => {
                let rate = (w.e_motor - motor_prev) / w.dt_s;
                w.e_motor - k * rate + (out - motor_prev + k * rate) * (-w.dt_s / k).exp()
            }
            false => w.e_motor,
        };
        motor_prev = w.e_motor;
        t += w.dt_s;
        let deviation = (out - w.e_nominal).abs();
        if deviation > worst {
            worst = deviation;
            worst_at = (t, w.line);
        }
    }
    std::println!(
        "  largest deviation from the nominal extrusion: {:.3} steps ({:.5} mm³) at t={:.3} s, line {} ({} windows, {:.2} s)",
        worst,
        worst / E_STEPS_PER_MM * filament_area(),
        worst_at.0,
        worst_at.1,
        x.windows.len(),
        t
    );
    assert!(worst <= bound, "the extrusion follows the nominal one within {bound} steps: {worst:.3} at t={:.3} s", worst_at.0);
    worst
}

/// The flow of the moves along their cruise (windows at the programmed speed): the volume
/// extruded per second against the one the sequence assumes (`E/length·F`), within 1 % (a few
/// steps per move, as ironing, are about the resolution of a per-move rate). The moves must reach
/// the speed of their `F` (the head along its path, on every kinematics: on a Core-XY, `F` applied
/// to the motors moved the head at `F/√2`): most of their time is cruise
fn check_flow(x: &Execution) {
    let (mut extruded, mut time, mut assumed) = (0.0f64, 0.0f64, 0.0f64);
    let mut extruding_time = 0.0f64;
    let mut motor_prev = 0.0;
    for w in &x.windows {
        if let Some(m) = x.assumed[w.line].filter(|m| m.filament_mm > 0.0 && m.length_mm > 1.0) {
            extruding_time += w.dt_s;
            if let Some(f) = m.feed_mm_s.filter(|f| (w.v_mean - f).abs() < 1.0e-3 * f) {
                extruded += w.e_motor - motor_prev;
                time += w.dt_s;
                assumed += m.filament_mm / m.length_mm * f * w.dt_s * E_STEPS_PER_MM;
            }
        }
        motor_prev = w.e_motor;
    }
    let to_mm3_s = |steps: f64| steps / E_STEPS_PER_MM * filament_area() / time;
    std::println!(
        "  flow at the programmed speed: {:.4} mm³/s extruded, {:.4} mm³/s assumed ({:.2} s of cruise)",
        to_mm3_s(extruded),
        to_mm3_s(assumed),
        time
    );
    assert!(time > 0.5 * extruding_time, "the moves reach their programmed speed: {time:.2} s of {extruding_time:.2} s");
    assert!((extruded / assumed - 1.0).abs() < 0.01, "the flow at the programmed speed: {extruded} steps, {assumed} assumed");
}

/// The layer fan in dynamic mode, `power` percent (`M106 S`): that power over the windows that do
/// not extrude (travel, rapids) and once stopped; over every window of a move that extrudes, from
/// that power up to full power linearly with the mean speed of the window, full power at the speed
/// of its full power ([HwiContract::FAN_LAYER_FULL_POWER_SPEED_PS]) and above
fn check_fan(x: &Execution, power: u8) {
    let min = f64::from(power) * 10.0;
    let full_speed = f64::from(hwa::Contract::FAN_LAYER_FULL_POWER_SPEED_PS);
    let rise = |v: f64| min + (1000.0 - min) * (v / full_speed).min(1.0);
    let (mut worst, mut top, mut top_expected) = (0.0f64, 0u16, 0.0f64);
    for w in &x.windows {
        let fan = w.fan.expect("the layer fan is in dynamic mode");
        assert!(fan <= 1000, "within [0, 100] %");
        assert!(f64::from(fan) >= min, "line {}: {fan} below its minimum", w.line);
        match x.assumed[w.line].filter(|m| m.filament_mm > 0.0) {
            Some(_) => {
                let expected = rise(w.v_mean);
                worst = worst.max((f64::from(fan) - expected).abs());
                top = top.max(fan);
                top_expected = top_expected.max(expected);
            }
            None => assert_eq!(f64::from(fan), min, "line {}: its minimum without extruding", w.line),
        }
    }
    std::println!(
        "  layer fan: {:.1} % at least, up to {:.1} % ({:.1} % at the top speed), {:.1} thousandths off its speed-scaled power at most",
        min / 10.0,
        f64::from(top) / 10.0,
        top_expected / 10.0,
        worst
    );
    // Two truncations to thousandths (the speed ratio and the power)
    assert!(worst <= 2.0, "the fan power follows the speed of the path: {worst:.1} thousandths off");
    assert!(f64::from(top) > min, "the fan rises above its minimum along the moves that extrude");
    // The sequences end with M107: off, the dynamic mode does not turn it on again
    assert_eq!(x.fan_stopped, Some(0), "off after the M107 that ends the sequence");
}

//#endregion

//#region Ironing

/// An ironing pass (as PrusaSlicer's): 10 lines of 10 mm, 0.1 mm apart, at 15 mm/s and 15 % flow
/// (0.005 mm of filament per mm), with pressure advance (`M900 K0.04`). `volumetric`: the `E`
/// words are volumes (mm³, `M200 D1.75`)
#[cfg(feature = "with-pressure-advance")]
fn ironing(volumetric: bool) -> std::string::String {
    let e = |filament_mm: f64| match volumetric {
        true => format!("{:.5}", filament_mm * filament_area()),
        false => format!("{filament_mm:.5}"),
    };
    let mut g = std::string::String::from("M83\nM900 K0.04\n");
    if volumetric {
        g.push_str(&format!("M200 D{FILAMENT_DIAMETER}\n"));
    }
    g.push_str("G0 X10 Y10 Z0.2 F9000\n");
    for i in 0..10 {
        let y = 10.0 + 0.1 * i as f64;
        let x = if i % 2 == 0 { 20 } else { 10 };
        g.push_str(&format!("G1 X{x} Y{y:.1} E{} F900\n", e(0.05)));
        if i < 9 {
            g.push_str(&format!("G1 X{x} Y{:.1} E{}\n", y + 0.1, e(0.0005)));
        }
    }
    g
}

/// Ironing with pressure advance and volumetric extrusion: the plastic of the sequence, in total
/// and per unit of time
#[cfg(all(feature = "with-pressure-advance", feature = "with-volumetric-extrusion"))]
#[futures_test::test]
async fn ironing_with_pressure_advance_and_volumetric_e_extrudes_the_assumed_plastic() {
    let x = run(&ironing(true)).await;
    check_total(&x);
    check_per_time(&x, 0.04, PA_BOUND);
    check_flow(&x);
}

/// Ironing with pressure advance (`E` in mm of filament): the plastic of the sequence, in total and
/// per unit of time
#[cfg(feature = "with-pressure-advance")]
#[futures_test::test]
async fn ironing_with_pressure_advance_extrudes_the_assumed_plastic() {
    let x = run(&ironing(false)).await;
    check_total(&x);
    check_per_time(&x, 0.04, PA_BOUND);
    check_flow(&x);
}

//#endregion

//#region Bridging

/// A bridge (as PrusaSlicer's): 5 lines of 30 mm, 0.5 mm apart, at 25 mm/s and 0.052 mm of
/// filament per mm (a 0.4 mm strand), a travel, another line; the layer fan in dynamic mode from
/// 5 % (`M106 S13 D1`). `k`: pressure advance (`M900 K`)
fn bridging(k: Option<f64>) -> std::string::String {
    let mut g = std::string::String::from("M83\n");
    if let Some(k) = k {
        g.push_str(&format!("M900 K{k}\n"));
    }
    g.push_str("M106 S13 D1\nG0 X10 Y20 Z0.4 F9000\n");
    for i in 0..5 {
        let y = 20.0 + 0.5 * i as f64;
        let x = if i % 2 == 0 { 40 } else { 10 };
        g.push_str(&format!("G1 X{x} Y{y:.1} E1.56000 F1500\n"));
        if i < 4 {
            g.push_str(&format!("G1 X{x} Y{:.1} E0.02600\n", y + 0.5));
        }
    }
    g.push_str("G0 X10 Y30 F9000\nG1 X40 Y30 E1.56000 F1500\nM107\n");
    g
}

/// Bridging with pressure advance: the plastic of the sequence, in total and per unit of time, and
/// the layer fan following the speed of the path
#[cfg(feature = "with-pressure-advance")]
#[futures_test::test]
async fn bridging_with_pressure_advance_extrudes_the_assumed_plastic_and_fans_uniformly() {
    let x = run(&bridging(Some(0.04))).await;
    check_total(&x);
    check_per_time(&x, 0.04, PA_BOUND);
    check_flow(&x);
    check_fan(&x, 5);
}

/// Bridging without pressure advance: the plastic of the sequence, in total and per unit of time
/// (the motor at the step closest to the nominal extrusion at the end of every window), and the
/// layer fan following the speed of the path
#[futures_test::test]
async fn bridging_without_pressure_advance_extrudes_the_assumed_plastic_and_fans_uniformly() {
    let x = run(&bridging(None)).await;
    check_total(&x);
    check_per_time(&x, 0.0, 0.5 + 1.0e-3);
    check_flow(&x);
    check_fan(&x, 5);
}

//#endregion

//#region Volumetric flow limit

/// Lines of 40 mm (and steps of 1 mm between them) extruding 0.08 mm³ per mm, volumetric `E`
/// (`M200 D1.75`), at 100 mm/s: 8 mm³/s, with the flow limit `M200 L<limit>` (`None`: unlimited)
#[cfg(feature = "with-volumetric-extrusion")]
fn fast_lines(limit: Option<f64>) -> std::string::String {
    let mut g = std::string::String::from("M83\nM200 D1.75");
    if let Some(limit) = limit {
        g.push_str(&format!(" L{limit}"));
    }
    g.push_str("\nG0 X10 Y10 Z0.2 F9000\n");
    for i in 0..4 {
        let (x, y) = (if i % 2 == 0 { 50 } else { 10 }, 10 + i);
        g.push_str(&format!("G1 X{x} Y{y} E3.2 F6000\nG1 X{x} Y{} E0.08\n", y + 1));
    }
    g
}

/// The windows of the moves that extrude in [fast_lines] (after `M83`, `M200` and the travel)
#[cfg(feature = "with-volumetric-extrusion")]
fn extruding(x: &Execution) -> impl Iterator<Item = &Window> {
    x.windows.iter().filter(|w| w.line > 2)
}

/// The highest path speed of the moves that extrude (mm/s)
#[cfg(feature = "with-volumetric-extrusion")]
fn top_speed(x: &Execution) -> f64 {
    extruding(x).map(|w| w.v_mean).fold(0.0, f64::max)
}

/// The flow limit (`M200 L4`, 4 mm³/s) caps the moves that extrude 0.08 mm³/mm at 50 mm/s (their
/// filament at 4 mm³/s over the cross-section of the filament), and they reach it; unlimited, they
/// run at their 100 mm/s. The plastic is the one of the sequence either way
#[cfg(feature = "with-volumetric-extrusion")]
#[futures_test::test]
async fn the_volumetric_flow_limit_caps_the_speed_of_the_extruding_moves() {
    let x = run(&fast_lines(None)).await;
    check_total(&x);
    assert!(top_speed(&x) > 95.0, "unlimited: {:.2} mm/s", top_speed(&x));
    let x = run(&fast_lines(Some(4.0))).await;
    check_total(&x);
    let cap = 4.0 / 0.08;
    assert!(top_speed(&x) <= cap * 1.002, "above the flow limit: {:.3} mm/s > {cap} mm/s", top_speed(&x));
    assert!(top_speed(&x) > cap * 0.98, "far below the flow limit: {:.3} mm/s < {cap} mm/s", top_speed(&x));
    // The flow over every 0.1 s of the moves that extrude: 4 mm³/s at most, within a motor step
    // (a window holds less than one at this filament speed)
    const INTERVAL_S: f64 = 0.1;
    let windows: Vec<&Window> = extruding(&x).collect();
    let mut worst: f64 = 0.0;
    for (i, start) in windows.iter().enumerate() {
        let mut dt = 0.0;
        for end in &windows[i + 1..] {
            dt += end.dt_s;
            if dt >= INTERVAL_S {
                worst = worst.max((end.e_motor - start.e_motor) / E_STEPS_PER_MM / dt * filament_area());
                break;
            }
        }
    }
    let step = filament_area() / E_STEPS_PER_MM / INTERVAL_S;
    assert!(worst > 3.5 && worst <= 4.0 + step, "flow off the limit: {worst:.3} mm³/s (a step: {step:.3})");
}

//#endregion

//#region Arcs

/// Arc-fitted extrusion (PrusaSlicer's `arc_fitting = emit_center`, volumetric `E`, `M83`), from a
/// PETG print: a piece of gyroid infill (arcs of 1.5-9 mm radius at 80 mm/s). `whole`: then its
/// wipe (arcs retracting at 400 mm/s), the retraction, the travel, the recovery and small arcs
/// (0.2-4 mm radius) at 25 mm/s. `k`: pressure advance (`M900 K`). Each arc is planned as several
/// chords
#[cfg(all(feature = "with-arcs", feature = "with-volumetric-extrusion"))]
fn arc_fitted_infill(whole: bool, k: Option<f64>) -> std::string::String {
    let mut g = std::string::String::from("M83\nM200 D1.75\n");
    if let Some(k) = k {
        g.push_str(&format!("M900 K{k}\n"));
    }
    g.push_str("G0 X137.887 Y82.183 Z2 F9000\n");
    g.push_str(
        "\
G1 F4800\n\
G2 X139.988 Y80.839 I-4.668 J-9.611 E.20352\n\
G2 X142.612 Y81.43 I1.638 J-1.152 E.24011\n\
G3 X142.709 Y84.745 I-5.379 J1.816 E.274\n\
G1 X142.657 Y84.821 E.0075\n\
G2 X140.458 Y84.301 I-1.359 J.84 E.20435\n\
G2 X137.126 Y84.083 I-1.751 J1.192 E.31314\n\
G3 X135.949 Y85.059 I-2.845 J-2.232 E.12543\n\
G3 X134.694 Y83.249 I2.521 J-3.088 E.18168\n\
G1 X134.824 Y83.016 E.02172\n",
    );
    if whole {
        g.push_str(
            "\
G1 F24000\n\
G1 X134.694 Y83.249 E-.03168\n\
G2 X135.949 Y85.059 I3.775 J-1.278 E-.265\n\
G2 X137.126 Y84.083 I-1.667 J-3.209 E-.18295\n\
G3 X140.458 Y84.301 I1.581 J1.41 E-.45674\n\
G3 X142.657 Y84.821 I.84 J1.359 E-.29806\n\
G1 X142.709 Y84.745 E-.01094\n\
G2 X142.612 Y81.43 I-5.476 J-1.499 E-.39965\n\
G3 X139.988 Y80.839 I-.986 J-1.743 E-.35022\n\
G3 X137.887 Y82.183 I-6.769 J-8.267 E-.29685\n\
G1 E-5.16428 F3000\n\
G1 Z2.4 F6000\n\
G1 X137.096 Y78.602 F30000\n\
G1 Z2 F6000\n\
G1 E7.45637 F3000\n\
G1 F1500\n\
G1 X137.027 Y78.66 E.00703\n\
G1 X136.528 Y78.971 E.04615\n\
G1 X136.34 Y79.026 E.01537\n\
G3 X136.177 Y78.761 I.238 J-.328 E.02506\n\
G3 X136.88 Y78.302 I2.53 J3.101 E.06602\n\
G3 X137.102 Y78.414 I.046 J.183 E.02117\n\
G1 X137.134 Y78.561 E.01174\n\
G1 F24000\n\
G1 X137.096 Y78.602 E-.00664\n",
        );
    }
    g
}

/// Arc-fitted extrusion, with its wipe, retraction and travel: the plastic of the sequence, in total
/// and per unit of time. The nominal extrusion of a chord is its share of the arc's length: the
/// chords add up to slightly less than the arc (hundredths of a step here), hence the bound slightly
/// above half a step
#[cfg(all(feature = "with-arcs", feature = "with-volumetric-extrusion"))]
#[futures_test::test]
async fn arc_fitted_extrusion_extrudes_the_assumed_plastic() {
    let x = run(&arc_fitted_infill(true, None)).await;
    check_total(&x);
    check_per_time(&x, 0.0, 0.5 + 0.05);
}

/// Arc-fitted extrusion with pressure advance: the plastic of the sequence, in total and per unit of
/// time. Only the extruding arcs: the nozzle model of [check_per_time] (the output lagging the motor)
/// does not hold for the retractions and recoveries, which pressure advance leaves alone
#[cfg(all(feature = "with-arcs", feature = "with-volumetric-extrusion", feature = "with-pressure-advance"))]
#[futures_test::test]
async fn arc_fitted_extrusion_with_pressure_advance_extrudes_the_assumed_plastic() {
    let x = run(&arc_fitted_infill(false, Some(0.04))).await;
    check_total(&x);
    check_per_time(&x, 0.04, PA_BOUND + 0.05);
}

//#endregion
