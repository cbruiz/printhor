//! The position of the motors, kept exact with a floating point type.
//!
//! The motors are always at a whole step. Accumulating the displacement of every segment into a
//! floating point position (`p += steps / steps_per_unit`) adds a rounding error per segment: in
//! `f32` up to half an ULP of the position (~7.6 nm at 200 mm), which grows without bound along a
//! job (a random walk of a few hundred thousand segments, or a drift when the roundings lean to one
//! side). The position of the next segment is corrected from it (`Segment::fix_deviation`), so once
//! that error crosses half a step the motion is redirected by a step that was never lost.
//!
//! Instead, [MotorPosition] counts the whole steps executed per axis (an integer: exact) since an
//! anchor (the floating point position where the count started) and derives the position from
//! them, `anchor + steps / steps_per_unit`: two roundings, whatever the number of segments. The
//! floating point type is kept (no fixed point position anywhere else).
//!
//! The anchor moves when someone else sets the position without stepping (homing, `G92`, `M206`,
//! the abort of a shaped motion) or the steps per unit change (`M92`): detected by comparing the
//! position at the start of each segment with the one published at the end of the previous one.
use crate::hwa;
use hwa::math::{CoordSel, Real, TVector};

/// The motor position as an anchor plus the whole steps executed since (see the module doc)
pub struct MotorPosition {
    /// The space position the step counts are relative to
    anchor: TVector<Real>,
    /// Whole steps executed since the anchor, per axis (signed)
    steps: TVector<i32>,
    /// The steps per space unit the counts were taken with
    steps_per_su: TVector<Real>,
    /// The positive ones of them (the axes whose position is derived from their steps)
    valid_spu: TVector<Real>,
    /// The position published by [MotorPosition::advance] (none yet: anchored at the first sync)
    published: Option<TVector<Real>>,
}

impl MotorPosition {
    pub const fn new() -> Self {
        Self {
            anchor: TVector::new(),
            steps: TVector::new(),
            steps_per_su: TVector::new(),
            valid_spu: TVector::new(),
            published: None,
        }
    }

    /// Called at the start of a segment with the `current` position (space units) and the steps
    /// per space unit: the count starts again from `current` when it is not the position this
    /// published last (someone else set it) or the steps per unit changed
    pub fn sync(&mut self, current: &TVector<Real>, steps_per_su: &TVector<Real>) {
        let axes = CoordSel::motion_relevant_axis();
        let current = current.selecting(axes);
        let steps_per_su = steps_per_su.selecting(axes);
        if self.published != Some(current) || self.steps_per_su != steps_per_su {
            self.anchor = current;
            self.steps = TVector::new_with_coord(axes, Some(0));
            self.steps_per_su = steps_per_su;
            // Checked once here, not at every segment: an axis without a positive steps per unit
            // keeps its position
            self.valid_spu = steps_per_su.map_values(|_, spu| spu.is_defined_positive().then_some(spu));
            self.published = Some(current);
        }
    }

    /// Adds the whole steps executed by a segment (`steps`: per axis, signed) and returns the new
    /// position (space units): `anchor + steps / steps_per_unit` per axis. The axes without steps
    /// per unit keep their position
    pub fn advance(&mut self, steps: &TVector<i32>) -> TVector<Real> {
        let anchor = self.anchor;
        let steps_per_su = self.valid_spu;
        // Only the axes that stepped are computed again (a conversion, a division and an addition
        // each): the others are where they were
        let mut position = self.published.unwrap_or(anchor);
        let mut counts = self.steps;
        steps.foreach_values(|axis, n| {
            if *n == 0 {
                return;
            }
            let total = counts.get_coord(axis).unwrap_or(0).saturating_add(*n);
            counts.set_coord(axis, Some(total));
            if let (Some(a), Some(spu)) = (anchor.get_coord(axis), steps_per_su.get_coord(axis)) {
                position.set_coord(axis, Some(a + Real::from_lit(total as i64, 0) / spu));
            }
        });
        self.steps = counts;
        self.published = Some(position);
        position
    }

    /// [Self::advance] with the steps of a segment as the interpolator counts them (`advanced`,
    /// without sign) and its direction: the motion axes only (the extruder is not a position)
    pub fn advance_along(&mut self, advanced: &TVector<u32>, unit_vector_dir: &TVector<Real>) -> TVector<Real> {
        let signed = advanced
            .selecting(CoordSel::motion_relevant_axis())
            .map_values(|axis, n| {
                if n == 0 {
                    return Some(0);
                }
                let n = i32::try_from(n).unwrap_or(i32::MAX);
                match unit_vector_dir.get_coord(axis) {
                    Some(dir) if dir < hwa::math::ZERO => Some(-n),
                    _ => Some(n),
                }
            });
        self.advance(&signed)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hwa::math;

    /// The signed whole steps of a displacement (as the stepper executes them)
    fn steps_of(dx: f32, spu: f32) -> TVector<i32> {
        TVector::new().with_coord(CoordSel::X, Some((dx * spu).round() as i32))
    }

    /// A long run of short segments back and forth: the position derived from the step count stays
    /// exactly on the step lattice, where accumulating the displacements in floating point drifts
    #[test]
    fn test_no_drift_along_many_segments() {
        let spu_x = 80.0f32;
        let spu = TVector::new().with_coord(CoordSel::X, Some(Real::from_f32(spu_x)));
        let start = TVector::new().with_coord(CoordSel::X, Some(Real::from_f32(117.3)));
        let mut exact = MotorPosition::new();
        exact.sync(&start, &spu);
        let mut accumulated = start;
        let mut lattice: i64 = 0;
        let mut position = start;
        for k in 0..200_000 {
            // 13 and 11 steps alternately forwards and backwards, with a net drift forwards
            let dx = match k % 4 {
                0 => 13.0 / spu_x,
                1 => -11.0 / spu_x,
                2 => 7.0 / spu_x,
                _ => -9.0 / spu_x,
            };
            let steps = steps_of(dx, spu_x);
            lattice += steps.get_coord(CoordSel::X).unwrap() as i64;
            exact.sync(&position, &spu);
            position = exact.advance(&steps);
            accumulated = accumulated + steps.map_values(|_, n| Some(Real::from_lit(n as i64, 0))) / spu;
        }
        let anchor = start.get_coord(CoordSel::X).unwrap().to_f64();
        let ideal = anchor + lattice as f64 / spu_x as f64;
        let got = position.get_coord(CoordSel::X).unwrap().to_f64();
        let accumulated = accumulated.get_coord(CoordSel::X).unwrap().to_f64();
        // Two roundings at most (the division and the addition): within two ULPs of f32
        let ulp = f32::EPSILON as f64 * ideal.abs();
        assert!((got - ideal).abs() <= 2.0 * ulp, "exact: {} vs {}", got, ideal);
        hwa::info!("drift after 200000 segments: exact {:e}, accumulated {:e}", got - ideal, accumulated - ideal);
    }

    /// The count starts again when someone else sets the position (G92, homing) or the steps per
    /// unit change (M92)
    #[test]
    fn test_reanchored_by_external_changes() {
        let spu = TVector::new().with_coord(CoordSel::X, Some(Real::from_f32(80.0)));
        let mut p = MotorPosition::new();
        let start = TVector::new().with_coord(CoordSel::X, Some(math::TEN));
        p.sync(&start, &spu);
        let pos = p.advance(&TVector::new().with_coord(CoordSel::X, Some(80)));
        assert_eq!(pos.get_coord(CoordSel::X), Some(Real::from_f32(11.0)));
        // Published and read back unchanged: continues
        p.sync(&pos, &spu);
        let pos = p.advance(&TVector::new().with_coord(CoordSel::X, Some(-40)));
        assert_eq!(pos.get_coord(CoordSel::X), Some(Real::from_f32(10.5)));
        // A G92 X0: anchored there
        let zero = TVector::new().with_coord(CoordSel::X, Some(math::ZERO));
        p.sync(&zero, &spu);
        let pos = p.advance(&TVector::new().with_coord(CoordSel::X, Some(8)));
        // The decimal 0.1 (8/80), as every backend rounds it (not the f32 literal 0.1000000015)
        assert_eq!(pos.get_coord(CoordSel::X), Some(Real::from_lit(1, 1)));
        // M92 X100: anchored at the current position with the new steps per unit
        let spu100 = TVector::new().with_coord(CoordSel::X, Some(math::ONE_HUNDRED));
        p.sync(&pos, &spu100);
        let pos = p.advance(&TVector::new().with_coord(CoordSel::X, Some(10)));
        assert_eq!(pos.get_coord(CoordSel::X), Some(Real::from_lit(1, 1) + Real::from_lit(1, 1)));
    }
}
