//! The plane of the arcs (`G17`/`G18`/`G19`) and the geometry of an arc in its plane (`G2`/`G3`).
//!
//! As RS274/NGC (LinuxCNC, GRBL): each plane has a first and a second axis, and the arc turns
//! clockwise (`G2`) as seen from the positive end of the axis normal to the plane, which is the
//! linear axis of a helix. The center offsets are the words of the plane axes:
//!
//! | Plane       | First, second axis | Offsets | Normal (helix) |
//! |-------------|--------------------|---------|----------------|
//! | `G17` XY    | X, Y               | I, J    | Z              |
//! | `G18` ZX    | Z, X               | K, I    | Y              |
//! | `G19` YZ    | Y, Z               | J, K    | X              |
//!
//! In the three planes `first × second = normal` (right-handed), so the clockwise sense of the
//! arc is the same in the coordinates of the plane: the geometry ([ArcGeometry]) works in them,
//! whatever the plane.
use crate::hwa;
use hwa::CoordSel;
#[allow(unused_imports)]
use hwa::math::{self, Real};

/// The plane of the arcs, modal (`G17`, the default, `G18`, `G19`)
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "with-defmt", derive(defmt::Format))]
pub enum Plane {
    /// `G17`
    #[default]
    XY,
    /// `G18`
    ZX,
    /// `G19`
    YZ,
}

/// An axis of the planes: none when the machine does not have it (a plane with a missing axis
/// can not be selected, see `G18`/`G19`)
macro_rules! axis {
    ($feature:literal, $axis:ident) => {{
        #[cfg(feature = $feature)]
        let axis = CoordSel::$axis;
        #[cfg(not(feature = $feature))]
        let axis = CoordSel::empty();
        axis
    }};
}

impl Plane {
    /// The first and second axes of the plane, and the one normal to it (the linear axis of a
    /// helix)
    pub const fn axes(&self) -> (CoordSel, CoordSel, CoordSel) {
        let (x, y, z) = (axis!("with-x-axis", X), axis!("with-y-axis", Y), axis!("with-z-axis", Z));
        match self {
            Plane::XY => (x, y, z),
            Plane::ZX => (z, x, y),
            Plane::YZ => (y, z, x),
        }
    }

    /// The center offsets of an arc along the first and second axes, from its `I`/`J`/`K` words
    pub const fn offsets(
        &self,
        i: Option<Real>,
        j: Option<Real>,
        k: Option<Real>,
    ) -> (Option<Real>, Option<Real>) {
        match self {
            Plane::XY => (i, j),
            Plane::ZX => (k, i),
            Plane::YZ => (j, k),
        }
    }

    /// Its G-code
    pub const fn code(&self) -> &'static str {
        match self {
            Plane::XY => "G17",
            Plane::ZX => "G18",
            Plane::YZ => "G19",
        }
    }
}

/// An arc in the coordinates of its plane (first, second axis): from the start point, around the
/// center, `travel` radians in the sense of the arc
#[cfg(feature = "with-arcs")]
#[derive(Clone, Copy, Debug)]
pub struct ArcGeometry {
    pub center: (Real, Real),
    pub radius: Real,
    /// The angle of the start point around the center
    pub start_angle: Real,
    /// The angular travel (positive, in the sense of the arc): 2π for a full circle
    pub travel: Real,
    pub clockwise: bool,
}

#[cfg(feature = "with-arcs")]
impl ArcGeometry {
    /// The arc from `p0` to `p1` (plane coordinates), with the center at `p0 + offsets` (`I`/`J`
    /// form) or of radius `r` (`R` form: positive the short arc, negative the long one). The same
    /// start and end point is a full circle (`I`/`J` form). The error tells what is wrong
    pub fn new(
        p0: (Real, Real),
        p1: (Real, Real),
        offsets: (Option<Real>, Option<Real>),
        r: Option<Real>,
        clockwise: bool,
    ) -> Result<Self, &'static str> {
        let (x0, y0) = p0;
        let (x1, y1) = p1;
        let (cx, cy) = match (offsets, r) {
            ((None, None), Some(r)) => {
                let dx = x1 - x0;
                let dy = y1 - y0;
                let d2 = dx * dx + dy * dy;
                if d2.is_negligible() {
                    return Err("R form requires distinct end point");
                }
                let h2 = (r * r) / d2 - Real::from_lit(25, 2);
                let mut h = match h2.sqrt() {
                    Some(h) if !h2.is_negligible() && h2.is_positive() => h,
                    _ => math::ZERO,
                };
                if clockwise {
                    h = -h;
                }
                if !r.is_positive() {
                    h = -h;
                }
                (x0 + dx * math::HALF - h * dy, y0 + dy * math::HALF + h * dx)
            }
            ((i, j), _) if i.is_some() || j.is_some() => {
                (x0 + i.unwrap_or(math::ZERO), y0 + j.unwrap_or(math::ZERO))
            }
            _ => return Err("missing the center offsets or R"),
        };
        let (r0x, r0y) = (x0 - cx, y0 - cy);
        let (r1x, r1y) = (x1 - cx, y1 - cy);
        let radius = match (r0x * r0x + r0y * r0y).sqrt() {
            Some(r) if !r.is_negligible() => r,
            _ => return Err("null radius"),
        };
        let two_pi = math::PI * math::TWO;
        let a0 = r0y.atan2(r0x);
        let a1 = r1y.atan2(r1x);
        let mut travel = if clockwise { a0 - a1 } else { a1 - a0 };
        if !travel.is_defined_positive() {
            travel += two_pi;
        }
        // Same start and end point means a full circle
        if (x1 - x0).is_negligible()
            && (y1 - y0).is_negligible()
            && (travel - two_pi).abs() < Real::from_lit(1, 3)
        {
            travel = two_pi;
        }
        Ok(Self { center: (cx, cy), radius, start_angle: a0, travel, clockwise })
    }

    /// Its length
    pub fn length(&self) -> Real {
        self.travel * self.radius
    }

    /// The point at `fraction` [0, 1] of the arc
    pub fn point(&self, fraction: Real) -> (Real, Real) {
        let angle = match self.clockwise {
            true => self.start_angle - self.travel * fraction,
            false => self.start_angle + self.travel * fraction,
        };
        (self.center.0 + self.radius * angle.cos(), self.center.1 + self.radius * angle.sin())
    }
}

#[cfg(all(test, feature = "with-arcs", feature = "with-x-axis", feature = "with-y-axis", feature = "with-z-axis"))]
mod tests {
    use super::*;

    fn r(v: f32) -> Real {
        Real::from_f32(v)
    }

    fn close(a: (Real, Real), b: (f32, f32)) -> bool {
        (a.0 - r(b.0)).abs() < r(1e-3) && (a.1 - r(b.1)).abs() < r(1e-3)
    }

    #[test]
    fn the_planes_map_their_axes_and_offsets() {
        let (i, j, k) = (Some(r(1.0)), Some(r(2.0)), Some(r(3.0)));
        assert_eq!(Plane::default(), Plane::XY);
        assert_eq!(Plane::XY.axes(), (CoordSel::X, CoordSel::Y, CoordSel::Z));
        assert_eq!(Plane::XY.offsets(i, j, k), (i, j));
        assert_eq!(Plane::ZX.axes(), (CoordSel::Z, CoordSel::X, CoordSel::Y));
        assert_eq!(Plane::ZX.offsets(i, j, k), (k, i), "G18: K along Z, I along X");
        assert_eq!(Plane::YZ.axes(), (CoordSel::Y, CoordSel::Z, CoordSel::X));
        assert_eq!(Plane::YZ.offsets(i, j, k), (j, k), "G19: J along Y, K along Z");
        assert_eq!(Plane::ZX.code(), "G18");
    }

    /// A quarter of a circle, clockwise and counter-clockwise, in the coordinates of the plane
    #[test]
    fn an_arc_turns_in_its_sense() {
        // From (0, -5) around the origin: clockwise goes through (-5, 0), counter-clockwise
        // through (5, 0)
        let cw = ArcGeometry::new((r(0.0), r(-5.0)), (r(-5.0), r(0.0)), (Some(r(0.0)), Some(r(5.0))), None, true).unwrap();
        assert!((cw.radius - r(5.0)).abs() < r(1e-4));
        assert!((cw.travel - math::PI * math::HALF).abs() < r(1e-4), "a quarter: {:?}", cw.travel);
        let mid = cw.point(math::HALF);
        assert!(close(mid, (-3.5355, -3.5355)), "{:?}", mid);
        let ccw = ArcGeometry::new((r(0.0), r(-5.0)), (r(-5.0), r(0.0)), (Some(r(0.0)), Some(r(5.0))), None, false).unwrap();
        assert!((ccw.travel - math::PI * Real::from_f32(1.5)).abs() < r(1e-4), "three quarters");
        assert!(close(ccw.point(Real::from_f32(1.0 / 3.0)), (5.0, 0.0)));
        assert!(close(ccw.point(math::ONE), (-5.0, 0.0)));
    }

    #[test]
    fn the_radius_form_takes_the_short_or_the_long_arc() {
        let short = ArcGeometry::new((r(0.0), r(0.0)), (r(10.0), r(0.0)), (None, None), Some(r(5.0)), true).unwrap();
        assert!((short.travel - math::PI).abs() < r(1e-3));
        assert!(close(short.center, (5.0, 0.0)));
        let r7 = ArcGeometry::new((r(0.0), r(0.0)), (r(10.0), r(0.0)), (None, None), Some(r(7.0)), true).unwrap();
        let long = ArcGeometry::new((r(0.0), r(0.0)), (r(10.0), r(0.0)), (None, None), Some(r(-7.0)), true).unwrap();
        assert!(r7.travel < math::PI && long.travel > math::PI);
        assert!((r7.travel + long.travel - math::PI * math::TWO).abs() < r(1e-3));
    }

    #[test]
    fn invalid_arcs_are_rejected() {
        let p = (r(1.0), r(1.0));
        assert!(ArcGeometry::new(p, p, (None, None), None, true).is_err(), "no center");
        assert!(ArcGeometry::new(p, p, (None, None), Some(r(5.0)), true).is_err(), "R with the same end");
        assert!(ArcGeometry::new(p, (r(5.0), r(1.0)), (Some(r(0.0)), Some(r(0.0))), None, true).is_err(), "null radius");
        let full = ArcGeometry::new(p, p, (Some(r(2.0)), None), None, false).unwrap();
        assert!((full.travel - math::PI * math::TWO).abs() < r(1e-4), "full circle");
    }

    /// G18 (ZX): from X70 Z10 around X75 Z10 (`I5 K0`), clockwise as seen from +Y: through Z5
    /// (below the start), counter-clockwise through Z15
    #[test]
    fn a_g18_arc_turns_clockwise_as_seen_from_y() {
        let plane = Plane::ZX;
        let (i, k) = (Some(r(5.0)), Some(r(0.0)));
        // (first, second) = (Z, X)
        let (p0, p1) = ((r(10.0), r(70.0)), (r(5.0), r(75.0)));
        let cw = ArcGeometry::new(p0, p1, plane.offsets(i, None, k), None, true).unwrap();
        assert!((cw.travel - math::PI * math::HALF).abs() < r(1e-4), "G2 to Z5 X75: a quarter");
        let mid = cw.point(math::HALF);
        assert!(mid.0 < r(10.0) && mid.1 > r(70.0), "below the start in Z: {:?}", mid);
        let ccw = ArcGeometry::new(p0, p1, plane.offsets(i, None, k), None, false).unwrap();
        assert!((ccw.travel - math::PI * Real::from_f32(1.5)).abs() < r(1e-4), "G3: three quarters");
        assert!(close(ccw.point(Real::from_f32(1.0 / 3.0)), (15.0, 75.0)), "through Z15");
    }
}
