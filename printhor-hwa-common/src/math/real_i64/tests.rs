//! The Q31.32 kernels against f64 references: random sweeps (a fixed LCG) and the edges
use super::*;
use std::vec::Vec;

/// One unit (2^-32)
const ULP: f64 = 1.0 / 4294967296.0;

/// Deterministic pseudo-random values (an LCG, the high bits)
struct Lcg(u64);

impl Lcg {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        self.0
    }

    /// Uniform in [lo, hi)
    fn uniform(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * ((self.next() >> 11) as f64 / (1u64 << 53) as f64)
    }

    /// Log-uniform magnitudes in [10^lo, 10^hi), random sign
    fn wide(&mut self, lo: f64, hi: f64) -> f64 {
        let m = 10f64.powf(self.uniform(lo, hi));
        if self.next() & 1 == 0 { m } else { -m }
    }
}

fn r(v: f64) -> Real {
    Real::from_f64(v)
}

#[track_caller]
fn assert_ulps(label: &str, got: Real, expected: f64, ulps: f64) {
    let err = (got.to_f64() - expected).abs() / ULP;
    assert!(err <= ulps, "{label}: got {} expected {expected} ({err} units)", got.to_f64());
}

#[test]
fn conversions_round_to_the_nearest_unit() {
    assert_eq!(Real::from_f32(1.0).to_bits(), ONE);
    assert_eq!(Real::from_f32(-2.5).to_bits(), -5 << 31);
    assert_eq!(Real::from_f64(0.1).to_bits(), 429_496_730);
    assert_eq!(Real::from_f64(-0.1).to_bits(), -429_496_730);
    assert_eq!(Real::from_f32(0.1).to_bits(), (0.1f32 as f64 * 4294967296.0).round() as i64);
    assert_eq!(Real::from_f64(1e-12).to_bits(), 0);
    assert_eq!(Real::from_f64(3e-10).to_bits(), 1);
    assert_eq!(Real::from_f64(-0.0).to_bits(), 0);
    assert_eq!(Real::from_f64(f64::NAN).to_bits(), 0);
    assert_eq!(Real::from_f32(f32::INFINITY).to_bits(), i64::MAX);
    assert_eq!(Real::from_f32(f32::NEG_INFINITY).to_bits(), i64::MIN);
    assert_eq!(Real::from_f64(1e12).to_bits(), i64::MAX);
    assert_eq!(Real::from_f64(-2147483648.0).to_bits(), i64::MIN);
    assert_eq!(Real::from_f64(-1e12).to_bits(), i64::MIN);
    // Const
    const HALF: Real = Real::from_f32(0.5);
    assert_eq!(HALF.to_bits(), 1 << 31);
    let mut rng = Lcg(1);
    for _ in 0..10_000 {
        let v = rng.wide(-9.0, 9.3);
        assert_ulps("from_f64", r(v), v, 0.5);
        assert_eq!(r(v).to_f64(), (v / ULP).round() * ULP);
    }
}

#[test]
fn literals_round_to_the_nearest_unit() {
    assert_eq!(Real::from_lit(1, 1).to_bits(), 429_496_730);
    assert_eq!(Real::from_lit(-1, 1).to_bits(), -429_496_730);
    assert_eq!(Real::from_lit(123_456, 3), r(123.456));
    assert_eq!(Real::from_lit(5, 0).to_bits(), 5 << 32);
    assert_eq!(Real::from_lit(i64::MAX, 0).to_bits(), i64::MAX);
    assert_eq!(Real::from_lit(i64::MIN, 0).to_bits(), i64::MIN);
    assert_eq!(Real::from_lit(-(1 << 31), 0).to_bits(), i64::MIN);
    assert_eq!(Real::from_lit(i64::MAX, 30), r(i64::MAX as f64 * 1e-30));
    assert_eq!(Real::from_lit(1, 40), Real::zero());
    assert_eq!(Real::from_lit(123_456_789_012_345, 10), r(12345.6789012345));
}

#[test]
fn the_arithmetic_saturates_and_rounds() {
    let mut rng = Lcg(2);
    for _ in 0..20_000 {
        let (a, b) = (r(rng.wide(-6.0, 4.5)), r(rng.wide(-6.0, 4.5)));
        let (fa, fb) = (a.to_f64(), b.to_f64());
        assert_ulps("add", a + b, fa + fb, 0.0);
        assert_ulps("sub", a - b, fa - fb, 0.0);
        // Exact references (i128): the nearest unit, ties away from zero
        let (ia, ib) = (a.to_bits() as i128, b.to_bits() as i128);
        let product = ia * ib;
        let q = (product.abs() + (1 << 31)) >> 32;
        assert_eq!((a * b).to_bits() as i128, product.signum() * q, "{fa} * {fb}");
        assert_eq!((-a) * b, -(a * b), "odd product");
        if ib != 0 {
            let n = ia << 32;
            let q = (n.abs() + ib.abs() / 2) / ib.abs() * (n.signum() * ib.signum());
            if q.abs() < 1 << 63 {
                assert_eq!((a / b).to_bits() as i128, q, "{fa} / {fb}");
            }
        }
    }
    let max = Real::from_bits(i64::MAX);
    let min = Real::from_bits(i64::MIN);
    assert_eq!(max + Real::one(), max);
    assert_eq!(min - Real::one(), min);
    assert_eq!(r(65536.0) * r(65536.0), max);
    assert_eq!(r(-65536.0) * r(65536.0), min);
    assert_eq!(Real::one() / Real::zero(), max);
    assert_eq!(-Real::one() / Real::zero(), min);
    assert_eq!(Real::zero() / Real::zero(), Real::zero());
    assert_eq!(r(1e6) / r(1e-6), max);
    assert_eq!(-min, max);
    assert_eq!(min.abs(), max);
    assert_eq!(r(2.0).powi(10), r(1024.0));
    assert_eq!(r(2.0).powi(-2), r(0.25));
    assert_eq!(r(10.0).powi(12), max);
    assert_eq!(r(0.5).recip(), r(2.0));
}

#[test]
fn integer_parts_truncate_towards_zero() {
    assert_eq!(r(-1.5).int(), -1);
    assert_eq!(r(1.5).int(), 1);
    assert_eq!(r(-0.25).to_i32(), Some(0));
    assert_eq!(r(-2.75).to_i64(), Some(-2));
    assert_eq!(r(2.5).round(), r(3.0));
    assert_eq!(r(-2.5).round(), r(-3.0));
    assert_eq!(r(-2.5).floor(), r(-3.0));
    assert_eq!(r(-2.5).ceil(), r(-2.0));
    assert_eq!(r(1.23456).rdp(2), r(1.23));
    assert_eq!(r(-1.235).rdp(2), r(-1.24));
    assert_eq!(r(0.1).rdp(1).to_bits(), 429_496_730);
    assert_eq!(format!("{:?}", r(0.1)), "0.1");
    assert_eq!(format!("{:?}", r(-12.5)), "-12.5");
    assert_eq!(format!("{:?}", r(3.0)), "3.0");
    assert_eq!(format!("{:?}", r(0.0)), "0.0");
    assert_eq!(format!("{:?}", r(-0.00004)), "0.0");
    assert_eq!(format!("{:?}", r(-0.000051)), "-0.0001");
    assert_eq!(format!("{:?}", r(2.02)), "2.02");
    assert_eq!(format!("{:?}", r(1234567.89999)), "1234567.9");
    assert_eq!(format!("{:?}", Real::from_bits(i64::MIN)), "-2147483648.0");
}

#[test]
fn the_roots_are_accurate() {
    let mut rng = Lcg(3);
    let mut values: Vec<f64> = (0..20_000).map(|_| rng.wide(-9.6, 9.33).abs()).collect();
    values.extend([ULP, 2.0 * ULP, 0.25, 1.0, 2.0, 4.0, 1e9, 2147483647.0]);
    for v in values {
        let x = r(v);
        let fx = x.to_f64();
        // Correctly rounded
        assert_ulps("sqrt", x.sqrt().unwrap(), fx.sqrt(), 0.5 + 1e-6);
        assert_ulps("cbrt", x.cbrt(), fx.cbrt(), 1.0);
        assert_ulps("-cbrt", (-x).cbrt(), -fx.cbrt(), 1.0);
    }
    assert_eq!(r(4.0).sqrt(), Some(r(2.0)));
    assert_eq!(r(-ULP).sqrt(), None);
    assert_eq!(Real::zero().sqrt(), Some(Real::zero()));
    assert_eq!(r(27.0).cbrt(), r(3.0));
    assert_eq!(Real::from_bits(i64::MAX).sqrt().unwrap().to_bits(), 199_032_864_766_430);
}

#[test]
fn the_circular_functions_are_accurate() {
    let mut rng = Lcg(4);
    for k in 0..20_000 {
        let v = match k % 2 {
            0 => rng.uniform(-7.0, 7.0),
            _ => rng.uniform(-1000.0, 1000.0),
        };
        let x = r(v);
        let fx = x.to_f64();
        // The reduction by a rounded 2π loses 0.04 units per turn
        let tol = 2.0 + fx.abs() / 6.28 * 0.05;
        assert_ulps("sin", x.sin(), fx.sin(), tol);
        assert_ulps("cos", x.cos(), fx.cos(), tol);
        let (s, c) = x.sin_cos();
        assert_eq!((s, c), (x.sin(), x.cos()));
        assert_eq!((-x).sin(), -x.sin(), "odd sine");
        assert_eq!((-x).cos(), x.cos(), "even cosine");
    }
    assert_eq!(Real::zero().sin(), Real::zero());
    assert_eq!(Real::zero().cos(), Real::one());
    assert_ulps("tan", r(1.0).tan(), 1f64.tan(), 4.0);
    assert!(r(core::f64::consts::FRAC_PI_2).tan() > r(1e8));
}

#[test]
fn the_inverse_circular_functions_are_accurate() {
    let mut rng = Lcg(5);
    for _ in 0..20_000 {
        let (y, x) = (r(rng.wide(-6.0, 9.0)), r(rng.wide(-6.0, 9.0)));
        let (fy, fx) = (y.to_f64(), x.to_f64());
        assert_ulps("atan2", y.atan2(x), fy.atan2(fx), 2.0);
        let c = r(rng.uniform(-1.0, 1.0));
        let fc = c.to_f64();
        // acos is ill conditioned near ±1: its error follows that of 1 - x² (one unit)
        let tol = 3.0 + 1.0 / (1.0 - fc * fc).max(1e-18).sqrt();
        assert_ulps("acos", c.acos(), fc.acos(), tol);
        assert_ulps("asin", c.asin(), fc.asin(), tol);
    }
    assert_eq!(Real::zero().atan2(Real::zero()), Real::zero());
    assert_eq!(Real::zero().atan2(-Real::one()), math::PI);
    assert_eq!(Real::one().atan2(Real::zero()), r(core::f64::consts::FRAC_PI_2));
    assert_eq!((-Real::one()).atan2(Real::zero()), -r(core::f64::consts::FRAC_PI_2));
    assert_eq!(Real::one().acos(), Real::zero());
    assert_eq!((-Real::one()).acos(), math::PI);
    assert_eq!(r(1.0 + 1e-6).acos(), Real::zero());
    assert_eq!(r(-1.0 - 1e-6).acos(), math::PI);
    assert_ulps("asin(1)", Real::one().asin(), core::f64::consts::FRAC_PI_2, 1.0);
}

#[test]
fn exp_and_ln_are_accurate() {
    let mut rng = Lcg(6);
    for _ in 0..20_000 {
        let v = rng.uniform(-22.0, 21.4);
        let x = r(v);
        let fx = x.to_f64();
        let e = fx.exp();
        // The argument is known to a unit: so is exp to e units
        assert_ulps("exp", x.exp(), e, 1.0 + e * 1e-15 / ULP + e);
        let p = r(rng.wide(-9.0, 9.3).abs());
        if p.is_defined_positive() {
            assert_ulps("ln", p.ln(), p.to_f64().ln(), 1.0);
        }
    }
    assert_eq!(Real::zero().exp(), Real::one());
    assert_eq!(r(30.0).exp().to_bits(), i64::MAX);
    assert_eq!(r(-30.0).exp(), Real::zero());
    assert_eq!(Real::one().ln(), Real::zero());
    assert_eq!(Real::zero().ln(), Real::zero());
    assert_eq!((-Real::one()).ln(), Real::zero());
    assert_ulps("ln 2", r(2.0).ln(), core::f64::consts::LN_2, 0.5);
}
