//! Bilinear mesh bed leveling (`with-mesh-leveling`), as Marlin's `AUTO_BED_LEVELING_BILINEAR`
//! and Klipper's `bed_mesh`: `G29` probes a grid of points of the bed, and the height of the bed
//! under the nozzle, interpolated between them, is added to the Z of the motors. See
//! `doc/MESH_LEVELING.md`.
//!
//! - The logical position (the G-code coordinates, `M114`) is the leveled one: the correction only
//!   lives in the projection to the motors (`Position::update_from_world_coordinates` and its
//!   inverse), so `G1 Z0.2` is 0.2 mm above the bed wherever it is, and the relative moves, the
//!   soft end-stops and the reports see a flat bed.
//! - The heights are the ones `G30` reports: above the bed plane the homing found (where the probe
//!   triggered at the safe homing point), so the height at that point is about 0.
//! - Between the points of the grid, bilinear; outside the probed area, the height of the nearest
//!   edge (Klipper's behaviour; Marlin extrapolates).
//! - It fades out with the height (`M420 Z`, Marlin's `ENABLE_LEVELING_FADE_HEIGHT`): the whole
//!   correction at Z0, none at the fade height and above, so that the part ends flat. `0`: no fade.
//! - A move along XY is a straight line in the motors: its Z correction goes linearly from one end
//!   to the other. Where the bed is not a plane (a warped bed) that line would leave the mesh, so
//!   the moves are split at the lines of the grid they cross (see [BedMesh::splits]), only as much
//!   as needed to keep the nozzle within [SPLIT_TOLERANCE_MM] of the mesh. A flat or tilted bed (a
//!   plane) needs no split.
//!
//! The mesh is a global state (the projections are free functions of the positions), behind a
//! critical section: only scalars are copied out of it.

#[cfg(any(feature = "with-motion-anthropomorphic-kinematics", feature = "with-motion-delta-kinematics"))]
compile_error!("with-mesh-leveling needs a Cartesian or Core-XY machine (its Z is the height of the tool)");
// The grid is over the bed: X and Y
#[cfg(not(all(feature = "with-x-axis", feature = "with-y-axis")))]
compile_error!("feature `with-mesh-leveling` requires `with-x-axis` and `with-y-axis`");

use crate::hwa;
use core::cell::RefCell;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use hwa::math::{self, Real};

/// The points of the grid along X (Marlin's `GRID_MAX_POINTS_X`, Klipper's `probe_count`): 2 to
/// 15. Each one takes a number of RAM (and of EEPROM with `M500`) per point of the other axis
#[const_env::env_item("MESH_LEVELING_POINTS_X")]
const MESH_LEVELING_POINTS_X: u8 = 3;

/// The points of the grid along Y: 2 to 15
#[const_env::env_item("MESH_LEVELING_POINTS_Y")]
const MESH_LEVELING_POINTS_Y: u8 = 3;

/// The margin (mm) of the probed area to the edges of the world size box around the world center
/// (the bed), as Marlin's `PROBING_MARGIN`: the probe also stays within what the nozzle can reach
/// (its offset, `M851`), the area centered on the world center (see [probed_area])
#[const_env::env_item("MESH_LEVELING_INSET_MM")]
const MESH_LEVELING_INSET_MM: f32 = 10.0;

/// The default fade height (mm, `M420 Z`), as Marlin's `DEFAULT_LEVELING_FADE_HEIGHT`: the
/// correction fades out linearly up to it. `0`: it never fades
#[const_env::env_item("MESH_LEVELING_FADE_HEIGHT_MM")]
const MESH_LEVELING_FADE_HEIGHT_MM: f32 = 10.0;

/// The largest deviation (mm) between a split move and the mesh (see [BedMesh::splits]): 1/20 of a
/// 0.2 mm layer
pub const SPLIT_TOLERANCE_MM: f32 = 0.01;

const fn points(n: u8) -> usize {
    if n < 2 {
        2
    } else if n > 15 {
        15
    } else {
        n as usize
    }
}

/// The points of the grid along X
pub const POINTS_X: usize = points(MESH_LEVELING_POINTS_X);
/// The points of the grid along Y
pub const POINTS_Y: usize = points(MESH_LEVELING_POINTS_Y);

/// Where a move is split (fractions of its length, increasing): at most one per line of the grid
pub type Splits = heapless::Vec<Real, { POINTS_X + POINTS_Y }>;

/// The candidate breakpoints of a move: its ends and the lines of the grid it crosses
type Breakpoints = heapless::Vec<Real, { POINTS_X + POINTS_Y + 2 }>;

/// The area `G29` probes (logical X, Y of the probe, not of the nozzle: `lo`, `hi`): the bed within
/// the margin ([MESH_LEVELING_INSET_MM], Marlin's `PROBING_MARGIN`) where the probe can go,
/// centered on the world center. The bed is the world size box (`size`) around the world center
/// (`center`: `DEFAULT_WORLD_CENTER_FU`, frame coordinates; `S/2` on an FDM whose bed has its corner
/// at X0 Y0, 110 × 110 for a 220 mm bed; `0` on a CNC whose origin is the middle of the table). The
/// nozzle stays within the travel (`travel_lo .. travel_hi`, which may extend off the bed, up to
/// the end-stops), so the probe within it shifted by its offset (`M851`). Where the probe cannot
/// reach one side, the other one gives up as much: the middle of the grid stays on the world center
/// (the Z homing point, `DEFAULT_Z_PROBE_POINT_FU`, by default), unlike Marlin's bilinear `G29`,
/// whose sides are clipped each on its own. `None` when the probe cannot reach the center
pub fn probed_area(
    travel: ([Real; 2], [Real; 2]),
    center: [Real; 2],
    size: [Real; 2],
    probe_offset: [Real; 2],
) -> Option<([Real; 2], [Real; 2])> {
    area_within(travel, center, size, probe_offset, Real::from_f32(MESH_LEVELING_INSET_MM))
}

fn area_within(
    (travel_lo, travel_hi): ([Real; 2], [Real; 2]),
    center: [Real; 2],
    size: [Real; 2],
    probe_offset: [Real; 2],
    inset: Real,
) -> Option<([Real; 2], [Real; 2])> {
    let (mut lo, mut hi) = ([math::ZERO; 2], [math::ZERO; 2]);
    for k in 0..2 {
        let half = size[k] / math::TWO;
        // How far each side reaches: the bed margin, or the probe (the nozzle within the travel)
        let low = (center[k] - half + inset).max(travel_lo[k] + probe_offset[k]);
        let high = (center[k] + half - inset).min(travel_hi[k] + probe_offset[k]);
        // The nearer one, on both sides of the center
        let reach = (center[k] - low).min(high - center[k]);
        if !reach.is_defined_positive() {
            return None;
        }
        (lo[k], hi[k]) = (center[k] - reach, center[k] + reach);
    }
    Some((lo, hi))
}

/// The fade height of the build (world units)
pub fn default_fade_height() -> Real {
    Real::from_f32(MESH_LEVELING_FADE_HEIGHT_MM)
}

/// The probed heights of the bed and how they apply
#[derive(Clone, Copy)]
pub struct BedMesh {
    /// The heights of the points (world units, above the bed plane of the homing): `[row][column]`,
    /// rows along Y (from the front), columns along X (from the left)
    heights: [[Real; POINTS_X]; POINTS_Y],
    /// The first point of the grid (X, Y)
    origin: [Real; 2],
    /// The distance between two points (X, Y)
    spacing: [Real; 2],
    /// Every point probed
    valid: bool,
    /// Applied (`M420 S1`, a `G29` that ends well)
    enabled: bool,
    /// `M420 Z`; `None`: the build default
    fade_height: Option<Real>,
}

impl BedMesh {
    pub const fn new() -> Self {
        Self {
            heights: [[math::ZERO; POINTS_X]; POINTS_Y],
            origin: [math::ZERO; 2],
            spacing: [math::ZERO; 2],
            valid: false,
            enabled: false,
            fade_height: None,
        }
    }

    /// Starts a new mesh over the probed area from `min` to `max` (X, Y): not valid (nor applied)
    /// until every point is set and [Self::finish]
    pub fn begin(&mut self, min: [Real; 2], max: [Real; 2]) {
        let gaps = [Real::from_lit(POINTS_X as i64 - 1, 0), Real::from_lit(POINTS_Y as i64 - 1, 0)];
        *self = Self {
            origin: min,
            spacing: [(max[0] - min[0]) / gaps[0], (max[1] - min[1]) / gaps[1]],
            fade_height: self.fade_height,
            ..Self::new()
        };
    }

    /// The X, Y of the point at column `i`, row `j`
    pub fn point(&self, i: usize, j: usize) -> [Real; 2] {
        [
            self.origin[0] + self.spacing[0] * Real::from_lit(i as i64, 0),
            self.origin[1] + self.spacing[1] * Real::from_lit(j as i64, 0),
        ]
    }

    /// The height of the point at column `i`, row `j`
    pub fn height_at(&self, i: usize, j: usize) -> Real {
        self.heights.get(j).and_then(|r| r.get(i)).copied().unwrap_or(math::ZERO)
    }

    pub fn set_height(&mut self, i: usize, j: usize, z: Real) {
        if let Some(h) = self.heights.get_mut(j).and_then(|r| r.get_mut(i)) {
            *h = z;
        }
    }

    /// Every point is set: valid (not applied yet)
    pub fn finish(&mut self) {
        self.valid = self.spacing[0].is_defined_positive() && self.spacing[1].is_defined_positive();
    }

    /// Forgets the mesh (`M502`): not valid, not applied, the build fade height
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    pub fn is_valid(&self) -> bool {
        self.valid
    }

    pub fn is_enabled(&self) -> bool {
        self.enabled
    }

    /// Valid and applied
    pub fn is_active(&self) -> bool {
        self.valid && self.enabled
    }

    /// Applies the mesh (or not). Only a valid one: `false` when asked to apply an invalid one
    pub fn set_enabled(&mut self, enabled: bool) -> bool {
        self.enabled = enabled && self.valid;
        self.enabled == enabled
    }

    pub fn fade_height(&self) -> Real {
        self.fade_height.unwrap_or_else(default_fade_height)
    }

    /// `None`: the build default
    pub fn set_fade_height(&mut self, height: Option<Real>) {
        self.fade_height = height.map(|h| h.max(math::ZERO));
    }

    /// The probed area: its first and last points (X, Y)
    pub fn area(&self) -> ([Real; 2], [Real; 2]) {
        (self.origin, self.point(POINTS_X - 1, POINTS_Y - 1))
    }

    /// The values `M500` stores (see [Self::store])
    pub const WORDS: usize = 7 + POINTS_X * POINTS_Y;

    /// Its [Self::WORDS] values, as `M500` stores them: applied (1/0), the fade height (`None`: the
    /// build default), the first point (X, Y), the spacing (X, Y), valid (1/0), the heights (by
    /// rows from the front)
    pub fn store(&self, mut put: impl FnMut(Option<Real>)) {
        let flag = |b: bool| Some(if b { math::ONE } else { math::ZERO });
        put(flag(self.enabled));
        put(self.fade_height);
        for v in self.origin.iter().chain(self.spacing.iter()) {
            put(Some(*v));
        }
        put(flag(self.valid));
        for row in self.heights.iter() {
            for z in row.iter() {
                put(Some(*z));
            }
        }
    }

    /// The mesh of the values of [Self::store]. Not valid (nor applied) when one is missing
    pub fn restore(mut get: impl FnMut() -> Option<Real>) -> Self {
        let mut m = Self::new();
        let enabled = get();
        m.fade_height = get().filter(|h| *h >= math::ZERO);
        let mut missing = enabled.is_none();
        for v in m.origin.iter_mut().chain(m.spacing.iter_mut()) {
            let w = get();
            missing |= w.is_none();
            *v = w.unwrap_or(math::ZERO);
        }
        let valid = get();
        missing |= valid.is_none();
        for row in m.heights.iter_mut() {
            for z in row.iter_mut() {
                let w = get();
                missing |= w.is_none();
                *z = w.unwrap_or(math::ZERO);
            }
        }
        if !missing && valid.is_some_and(|v| !v.is_zero()) {
            m.finish();
            m.set_enabled(enabled.is_some_and(|e| !e.is_zero()));
        }
        m
    }

    /// The column (row) of the cell `v` is in, and where in it (0 to 1). Outside the grid, the
    /// edge
    fn cell(v: Real, origin: Real, spacing: Real, n: usize) -> (usize, Real) {
        if !spacing.is_defined_positive() {
            return (0, math::ZERO);
        }
        let last = Real::from_lit(n as i64 - 1, 0);
        let u = ((v - origin) / spacing).max(math::ZERO).min(last);
        let i = (u.floor().int().max(0) as usize).min(n - 2);
        (i, u - Real::from_lit(i as i64, 0))
    }

    /// The height of the bed at `x`, `y`: bilinear between the four points around it, the
    /// nearest edge outside the grid
    pub fn height(&self, x: Real, y: Real) -> Real {
        let (i, tx) = Self::cell(x, self.origin[0], self.spacing[0], POINTS_X);
        let (j, ty) = Self::cell(y, self.origin[1], self.spacing[1], POINTS_Y);
        let front = self.heights[j][i] + (self.heights[j][i + 1] - self.heights[j][i]) * tx;
        let back = self.heights[j + 1][i] + (self.heights[j + 1][i + 1] - self.heights[j + 1][i]) * tx;
        front + (back - front) * ty
    }

    /// The share of the correction at the height `z`: 1 at Z0 (and below), none at the fade
    /// height and above
    fn fade(&self, z: Real) -> Real {
        let h = self.fade_height();
        if !h.is_defined_positive() || z <= math::ZERO {
            math::ONE
        } else if z >= h {
            math::ZERO
        } else {
            math::ONE - z / h
        }
    }

    /// What the motors add to the logical `z` at `x`, `y`: the height of the bed, faded with `z`.
    /// Zero when not active
    pub fn correction(&self, x: Real, y: Real, z: Real) -> Real {
        match self.is_active() {
            true => self.height(x, y) * self.fade(z),
            false => math::ZERO,
        }
    }

    /// The logical Z of the motors at `z_motors` (the inverse of [Self::correction]): with the
    /// fade, `z_motors = z + m·(1 − z/H)` between Z0 and the fade height `H`
    pub fn unlevel(&self, x: Real, y: Real, z_motors: Real) -> Real {
        if !self.is_active() {
            return z_motors;
        }
        let m = self.height(x, y);
        let h = self.fade_height();
        // The slope of z_motors against z: positive unless the bed is off by more than the fade
        // height (then the fade is ignored below it)
        let slope = match h.is_defined_positive() {
            true => math::ONE - m / h,
            false => math::ZERO,
        };
        if z_motors <= m || !slope.is_defined_positive() {
            // Below Z0 (or no fade): the whole correction
            z_motors - m
        } else if z_motors >= h {
            z_motors
        } else {
            (z_motors - m) / slope
        }
    }

    /// Where the move from `from` to `to` (X, Y) is split so that the nozzle stays within
    /// [SPLIT_TOLERANCE_MM] of the mesh: none when the correction is linear along it (a plane, or
    /// within one cell along a line of the grid), else at some of the lines of the grid it crosses
    /// (the bilinear mesh bends there). The candidates are kept greedily: each piece is as long as
    /// its chord stays within the tolerance at the crossings and at the middle of the cells
    /// between them (where a bilinear cell bulges most along a line)
    pub fn splits(&self, from: [Real; 2], to: [Real; 2]) -> Splits {
        let mut out = Splits::new();
        if !self.is_active() {
            return out;
        }
        let d = [to[0] - from[0], to[1] - from[1]];
        let mut t = Breakpoints::new();
        let _ = t.push(math::ZERO);
        for (axis, n) in [(0usize, POINTS_X), (1usize, POINTS_Y)] {
            if d[axis].is_negligible() {
                continue;
            }
            for k in 0..n {
                let line = self.origin[axis] + self.spacing[axis] * Real::from_lit(k as i64, 0);
                let tk = (line - from[axis]) / d[axis];
                if tk > math::ZERO && tk < math::ONE {
                    let _ = t.push(tk);
                }
            }
        }
        if t.len() < 2 {
            return out;
        }
        let _ = t.push(math::ONE);
        t.sort_unstable();
        let at = |tk: Real| self.height(from[0] + d[0] * tk, from[1] + d[1] * tk);
        let tolerance = Real::from_f32(SPLIT_TOLERANCE_MM);
        // The chord from t[s] to t[e] is within the tolerance at the crossings and the middles of
        // the cells between them
        let fits = |s: usize, e: usize| -> bool {
            let (ts, te) = (t[s], t[e]);
            let span = te - ts;
            if !span.is_defined_positive() {
                return true;
            }
            let (hs, he) = (at(ts), at(te));
            let chord = |tk: Real| hs + (he - hs) * (tk - ts) / span;
            (s..e).all(|k| {
                let mid = (t[k] + t[k + 1]) * math::HALF;
                (at(mid) - chord(mid)).abs() <= tolerance
                    && (k == s || (at(t[k]) - chord(t[k])).abs() <= tolerance)
            })
        };
        let last = t.len() - 1;
        let mut s = 0;
        while s < last {
            let mut e = s + 1;
            while e < last && fits(s, e + 1) {
                e += 1;
            }
            if e < last {
                let _ = out.push(t[e]);
            }
            s = e;
        }
        out
    }
}

static MESH: Mutex<CriticalSectionRawMutex, RefCell<BedMesh>> = Mutex::new(RefCell::new(BedMesh::new()));

/// Reads the mesh
pub fn with<R>(f: impl FnOnce(&BedMesh) -> R) -> R {
    MESH.lock(|m| f(&m.borrow()))
}

/// Changes the mesh. The positions must be rebased after a change that moves the correction (see
/// `GCodeProcessor::change_mesh`): the motors stay where they are, their logical Z changes
pub fn update<R>(f: impl FnOnce(&mut BedMesh) -> R) -> R {
    MESH.lock(|m| f(&mut m.borrow_mut()))
}

/// The mesh is valid and applied
pub fn is_active() -> bool {
    with(|m| m.is_active())
}

/// See [BedMesh::correction]
pub fn correction(x: Real, y: Real, z: Real) -> Real {
    with(|m| m.correction(x, y, z))
}

/// See [BedMesh::unlevel]
pub fn unlevel(x: Real, y: Real, z_motors: Real) -> Real {
    with(|m| m.unlevel(x, y, z_motors))
}

/// See [BedMesh::splits]
pub fn splits(from: [Real; 2], to: [Real; 2]) -> Splits {
    with(|m| m.splits(from, to))
}

#[cfg(test)]
mod tests {
    use super::*;
    use hwa::drivers::motion_driver::probe_reaches;

    fn r(v: f64) -> Real {
        Real::from_f32(v as f32)
    }

    fn close(a: Real, b: f64, tol: f64) -> bool {
        (a.to_f64() - b).abs() <= tol
    }

    /// A mesh over 0..200 (X) and 0..100 (Y) whose heights follow `f`, applied
    fn mesh(f: impl Fn(f64, f64) -> f64) -> BedMesh {
        let mut m = BedMesh::new();
        m.begin([r(0.0), r(0.0)], [r(200.0), r(100.0)]);
        for j in 0..POINTS_Y {
            for i in 0..POINTS_X {
                let [x, y] = m.point(i, j);
                m.set_height(i, j, r(f(x.to_f64(), y.to_f64())));
            }
        }
        m.finish();
        assert!(m.set_enabled(true));
        m
    }

    /// The area of `G29`: the bed (the world size around the world center, frame coordinates)
    /// within the margin and the reach of the probe, centered on the world center. A P3Steel: 220 ×
    /// 220, the world center at 110, 110, the end-stops 18.2 mm left of and 21 mm in front of X0 Y0
    /// (`DEFAULT_WORLD_ORIGIN_WU`), the probe 33 mm right of and 4 mm in front of the nozzle: X
    /// 14.8..205.2 Y 25..195, the middle point at 110, 110 (15 mm of the front of the bed and 5 mm of
    /// its right left out). Each side on its own (Marlin's bilinear `G29`), it was X 14.8..210 Y
    /// 10..195: the middle point at 112.4, 102.5, 8 mm from the Z homing point
    #[test]
    fn the_probed_area_is_the_bed_within_reach_centered_on_the_world_center() {
        let (center, size) = ([r(110.0), r(110.0)], [r(220.0), r(220.0)]);
        // Every point of the grid reachable by the nozzle (the point minus the offset, within the
        // travel), as G29 checks it (G30): the edges of the area are the edges of the reach, where
        // a rounding error may land a point past them
        let reachable = |travel: ([Real; 2], [Real; 2]), (lo, hi): ([Real; 2], [Real; 2]), offset: [Real; 2]| {
            let mut m = BedMesh::new();
            m.begin(lo, hi);
            for j in 0..POINTS_Y {
                for i in 0..POINTS_X {
                    let p = m.point(i, j);
                    for k in 0..2 {
                        let nozzle = p[k] - offset[k];
                        assert!(
                            probe_reaches(nozzle, Some(travel.0[k]), Some(travel.1[k])),
                            "point ({i}, {j}): nozzle {} out of {}..{}",
                            nozzle.to_f64(),
                            travel.0[k].to_f64(),
                            travel.1[k].to_f64()
                        );
                    }
                }
            }
        };
        let travel = ([r(-18.2), r(-21.0)], [r(201.8), r(199.0)]);
        let probe = [r(33.0), r(-4.0)];
        let (lo, hi) = area_within(travel, center, size, probe, r(10.0)).unwrap();
        // X: the probe reaches 14.8 at the nozzle minimum (95.2 from the center, the right gives up
        // as much); Y: the probe reaches 195 at the nozzle maximum (85 from the center, the front
        // gives up as much)
        for (v, expected) in [(lo[0], 14.8), (hi[0], 205.2), (lo[1], 25.0), (hi[1], 195.0)] {
            assert!(close(v, expected, 1e-3), "{} vs {expected}", v.to_f64());
        }
        reachable(travel, (lo, hi), probe);
        // The middle point of the grid (3 × 3: the point 1, 1) at the world center
        let mut m = BedMesh::new();
        m.begin(lo, hi);
        let middle = m.point((POINTS_X - 1) / 2, (POINTS_Y - 1) / 2);
        if POINTS_X % 2 == 1 && POINTS_Y % 2 == 1 {
            assert!(close(middle[0], 110.0, 1e-3) && close(middle[1], 110.0, 1e-3), "{:?}", middle.map(|v| v.to_f64()));
        }
        // Other end-stop positions and probe offsets: centered on the world center, always
        // reachable, never off the bed margin, and one side as far as it can go
        for h in [-18.2, -17.3, -21.0, -5.5, -33.3, -0.1] {
            for p in [33.0, -4.0, 27.3, -41.7, 0.3] {
                let travel = ([r(h), r(h)], [r(h + 220.0), r(h + 220.0)]);
                let probe = [r(p), r(-p)];
                let (lo, hi) = area_within(travel, center, size, probe, r(10.0)).unwrap();
                reachable(travel, (lo, hi), probe);
                for k in 0..2 {
                    assert!(lo[k].to_f64() >= 10.0 - 1e-3 && hi[k].to_f64() <= 210.0 + 1e-3, "{h} {p}");
                    assert!(close(lo[k] + hi[k], 220.0, 1e-3), "{h} {p}: centered, {}..{}", lo[k].to_f64(), hi[k].to_f64());
                    let (low, high) = ((travel.0[k] + probe[k]).to_f64().max(10.0), (travel.1[k] + probe[k]).to_f64().min(210.0));
                    assert!(close(lo[k], low, 1e-3) || close(hi[k], high, 1e-3), "{h} {p}: {}..{}", lo[k].to_f64(), hi[k].to_f64());
                }
            }
        }
        // Without a probe offset nor end-stops off the bed: the bed within its margin
        let bed = ([r(0.0), r(0.0)], [r(220.0), r(220.0)]);
        let (lo, hi) = area_within(bed, center, size, [r(0.0), r(0.0)], r(10.0)).unwrap();
        assert!(close(lo[0], 10.0, 1e-3) && close(hi[1], 210.0, 1e-3));
        // A CNC whose origin is the middle of a 300 × 300 table: centered on X0 Y0
        let table = ([r(-150.0), r(-150.0)], [r(150.0), r(150.0)]);
        let (lo, hi) = area_within(table, [r(0.0), r(0.0)], [r(300.0), r(300.0)], [r(0.0), r(0.0)], r(10.0)).unwrap();
        assert!(close(lo[0], -140.0, 1e-3) && close(hi[0], 140.0, 1e-3) && close(lo[1], -140.0, 1e-3));
        // A probe far to the right of the nozzle: it reaches X 131.8 at the least, past the center
        // (the middle of the grid would not be there): no area
        assert!(area_within(travel, center, size, [r(150.0), r(0.0)], r(10.0)).is_none());
        // A probe that cannot reach the bed at all: no area
        assert!(area_within(travel, center, size, [r(250.0), r(0.0)], r(10.0)).is_none());
        assert!(area_within(travel, center, size, [r(0.0), r(-230.0)], r(10.0)).is_none());
    }

    #[test]
    fn a_plane_is_interpolated_exactly_and_held_outside() {
        let plane = |x: f64, y: f64| 0.002 * x - 0.003 * y + 0.1;
        let m = mesh(plane);
        for (x, y) in [(0.0, 0.0), (37.0, 81.0), (200.0, 100.0), (123.4, 5.6)] {
            assert!(close(m.height(r(x), r(y)), plane(x, y), 1e-5), "{x} {y}");
        }
        // Outside: the nearest edge
        assert!(close(m.height(r(-20.0), r(50.0)), plane(0.0, 50.0), 1e-5));
        assert!(close(m.height(r(250.0), r(150.0)), plane(200.0, 100.0), 1e-5));
        // A plane is linear along any move: never split
        assert!(m.splits([r(-10.0), r(-5.0)], [r(210.0), r(105.0)]).is_empty());
    }

    #[test]
    fn the_correction_fades_with_the_height_and_unlevel_inverts_it() {
        let mut m = mesh(|x, _| 0.001 * x);
        m.set_fade_height(Some(r(10.0)));
        let (x, y) = (r(150.0), r(40.0));
        assert!(close(m.correction(x, y, r(0.0)), 0.15, 1e-5));
        assert!(close(m.correction(x, y, r(5.0)), 0.075, 1e-5));
        assert!(close(m.correction(x, y, r(10.0)), 0.0, 1e-6));
        assert!(close(m.correction(x, y, r(-0.2)), 0.15, 1e-5));
        for z in [-0.5, 0.0, 0.2, 3.0, 9.99, 10.0, 25.0] {
            let motors = r(z) + m.correction(x, y, r(z));
            assert!(close(m.unlevel(x, y, motors), z, 1e-4), "z {z}");
        }
        // No fade: the whole correction at every height
        m.set_fade_height(Some(r(0.0)));
        assert!(close(m.correction(x, y, r(100.0)), 0.15, 1e-5));
        assert!(close(m.unlevel(x, y, r(100.15)), 100.0, 1e-3));
        // Not applied: nothing
        m.set_enabled(false);
        assert!(close(m.correction(x, y, r(0.0)), 0.0, 1e-9));
        assert!(close(m.unlevel(x, y, r(1.0)), 1.0, 1e-9));
    }

    #[test]
    fn an_invalid_mesh_is_never_applied() {
        let mut m = BedMesh::new();
        assert!(!m.set_enabled(true));
        assert!(!m.is_active());
        assert!(m.set_enabled(false));
        m.begin([r(0.0), r(0.0)], [r(100.0), r(100.0)]);
        assert!(!m.set_enabled(true));
        m.finish();
        assert!(m.set_enabled(true) && m.is_active());
        // A new probing invalidates it, keeping the fade height
        m.set_fade_height(Some(r(4.0)));
        m.begin([r(0.0), r(0.0)], [r(100.0), r(100.0)]);
        assert!(!m.is_active() && close(m.fade_height(), 4.0, 1e-6));
    }

    #[test]
    fn the_stored_mesh_is_restored_as_it_was() {
        let mut m = mesh(|x, y| 0.001 * x - 0.002 * y);
        m.set_fade_height(Some(r(6.0)));
        let mut words: heapless::Vec<Option<Real>, { BedMesh::WORDS }> = heapless::Vec::new();
        m.store(|v| {
            let _ = words.push(v);
        });
        assert_eq!(words.len(), BedMesh::WORDS);
        let mut it = words.iter().copied();
        let back = BedMesh::restore(|| it.next().flatten());
        assert!(back.is_active() && close(back.fade_height(), 6.0, 1e-6));
        assert!(close(back.height(r(150.0), r(30.0)), m.height(r(150.0), r(30.0)).to_f64(), 1e-6));
        // A missing value (an image of a build without the feature): no mesh
        let mut it = words.iter().copied().enumerate().map(|(k, v)| if k == 9 { None } else { v });
        let broken = BedMesh::restore(|| it.next().flatten());
        assert!(!broken.is_valid() && !broken.is_active());
        // The build default fade height when not set
        let fresh = BedMesh::new();
        fresh.store(|_| {});
        assert!(close(fresh.fade_height(), MESH_LEVELING_FADE_HEIGHT_MM as f64, 1e-6));
    }

    #[test]
    fn a_warped_bed_splits_the_moves_where_they_leave_the_mesh() {
        // A bowl: high at the edges, low in the middle (a bilinear mesh bends at its lines)
        let bowl = |x: f64, y: f64| 0.0004 * ((x - 100.0).powi(2) / 100.0 + (y - 50.0).powi(2) / 25.0);
        let m = mesh(bowl);
        let (from, to) = ([r(-5.0), r(10.0)], [r(205.0), r(90.0)]);
        let splits = m.splits(from, to);
        assert!(!splits.is_empty(), "a long move over a bowl is split");
        // The pieces follow the mesh within the tolerance, at the ends of every piece and between
        let mut ends: heapless::Vec<f64, 64> = heapless::Vec::new();
        let _ = ends.push(0.0);
        for s in splits.iter() {
            let _ = ends.push(s.to_f64());
        }
        let _ = ends.push(1.0);
        let at = |t: f64| {
            let (x, y) = (
                from[0].to_f64() + (to[0].to_f64() - from[0].to_f64()) * t,
                from[1].to_f64() + (to[1].to_f64() - from[1].to_f64()) * t,
            );
            m.height(r(x), r(y)).to_f64()
        };
        for w in ends.windows(2) {
            let (a, b) = (w[0], w[1]);
            assert!(b > a);
            for k in 0..=50 {
                let t = a + (b - a) * k as f64 / 50.0;
                let chord = at(a) + (at(b) - at(a)) * (t - a) / (b - a);
                // Within the tolerance, plus the bulge of a bilinear cell between two samples
                assert!((at(t) - chord).abs() <= SPLIT_TOLERANCE_MM as f64 * 1.5, "t {t} in [{a}, {b}]");
            }
        }
        // A short move inside a cell is never split
        assert!(m.splits([r(10.0), r(10.0)], [r(20.0), r(12.0)]).is_empty());
    }
}
