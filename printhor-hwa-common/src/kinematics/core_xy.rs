//! Core-XY Kinematics transformation
//!
//! The standard convention (Marlin's `CORE_XY`, Klipper's `corexy`): the motor of the X driver is
//! **A = X + Y** and the motor of the Y driver is **B = X − Y** (both in world units of belt). So
//! X = (A + B) / 2 and Y = (A − B) / 2: a move of the head along X turns both motors the same way,
//! a move along Y turns them opposite.
//!
//! The feed rate (`F`) and the path accelerations (`M204`) are of the head along its path (the
//! motion planner measures the path in the world, see `prepare_displacement`): the motors move √2
//! times as much as the head along X and Y. The per-axis limits (max speed, acceleration, jerk) are
//! of the motors.
//!
//! # End-stops and homing
//!
//! The end-stops are **head axes**, not motors: the X end-stop is triggered by the X of the head
//! (whatever motors move it), as `X_MIN` in Marlin. The homing moves the head along one world axis
//! at a time (X, then Y), watching only the end-stop of that axis, and stops every motor at once
//! when it triggers (stopping one motor alone would turn the move into a diagonal). By default the
//! end-stops are at the minimum of each axis; `X_HOME_TO_MAX`/`Y_HOME_TO_MAX` (see
//! [crate::HwiContract::HOMING_TO_MAX]) home towards the maximum instead (e.g. a Voron).
//!
//! # Checking the wiring
//!
//! The firmware assumes A on the X driver and B on the Y driver, each turning as the convention
//! says. With the head away of the frame, send a short relative `G1 X10` (`G91` first) and see
//! where the head goes:
//!
//! | `G1 X+` moves the head to… | Fix                                                        |
//! |----------------------------|------------------------------------------------------------|
//! | +X                         | Right. Check also that `G1 Y+` goes to +Y (last row)       |
//! | −X                         | Invert both motors: `INVERT_X_DIR` and `INVERT_Y_DIR`      |
//! | +Y                         | Invert the motor B: `INVERT_Y_DIR`                         |
//! | −Y                         | Invert the motor A: `INVERT_X_DIR`                         |
//! | X right, but `G1 Y+` → −Y  | Swap the motors A and B (connectors, or the driver pins)   |
//!
//! The `INVERT_*_DIR` variables are read at build time (see
//! [crate::HwiContract::STEPPER_DIR_INVERTED]). Swapping A and B mirrors Y; swapping them and
//! inverting both mirrors X. Marlin's `COREYX` (B = Y − X) is this convention with the motor B
//! inverted.
use crate as hwa;
use hwa::CoordSel;
use hwa::kinematics::WorldToSpaceTransformer;
use hwa::math::{Real, TVector};

pub struct CoreXYTransformer;
impl WorldToSpaceTransformer for CoreXYTransformer {
    fn project_to_space(&self, _world_pos: &TVector<Real>) -> Result<TVector<Real>, ()> {
        cfg_if::cfg_if! {
            if #[cfg(all(feature = "with-x-axis", feature = "with-y-axis"))] {
                let mut space_pos = _world_pos.clone();
                let _x = _world_pos.get_coord(CoordSel::X);
                let _y = _world_pos.get_coord(CoordSel::Y);
                if let Some(x) = _x {
                    if let Some(y) = _y {
                        space_pos.set_coord(CoordSel::X, Some(x + y));
                        space_pos.set_coord(CoordSel::Y, Some(x - y));
                        return Ok(space_pos)
                    }
                }
            }
            else {
                compile_error!("CoreXY requires with-x-axis and with-y-axis");
            }
        }
        Err(())
    }

    fn project_to_world(&self, _space_coordinate: &TVector<Real>) -> Result<TVector<Real>, ()> {
        cfg_if::cfg_if! {
            if #[cfg(all(feature = "with-x-axis", feature = "with-y-axis"))] {
                let mut world_pos = _space_coordinate.clone();
                let _x = _space_coordinate.get_coord(CoordSel::X);
                let _y = _space_coordinate.get_coord(CoordSel::Y);
                if let Some(x) = _x {
                    if let Some(y) = _y {
                        world_pos.set_coord(CoordSel::X, Some((x + y) / hwa::math::TWO));
                        world_pos.set_coord(CoordSel::Y, Some((x - y) / hwa::math::TWO));
                        return Ok(world_pos)
                    }
                }
            }
            else {
                compile_error!("CoreXY requires with-x-axis and with-y-axis");
            }
        }
        Err(())
    }
}

pub use CoreXYTransformer as DefaultTransformer;
