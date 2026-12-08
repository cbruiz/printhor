//! The `f32` operations of the f32 backend ([super::Real], `real_f32.rs`) with
//! `float-point-f32-qfplib-impl`, on the MCU: the routines of Qfplib-M0 ([printhor_qfplib]),
//! hand-written for the Cortex-M0/M0+, in place of the compiler's (`f32_ops.rs`, the same
//! functions, which the backend keeps on the host).
//!
//! The results are the compiler's for the four operations and the square root, correctly rounded
//! in both, but for Qfplib's deviations from IEEE 754, which become the backend's: a NaN is an
//! infinity (of its sign) and a denormal is zero, on input and on output. The transcendental
//! functions are accurate to about 1 ulp (`micromath`'s, of the f32 backend on the MCU, to
//! 10⁻³–10⁻⁴). The rounding to integers and the conversions are Qfplib's conversions and bit tests:
//! no float routine of the compiler is left in [super::Real]'s operations.
//!
//! The tests of the bindings and of these functions against the compiler's run on an emulated
//! Cortex-M0 (`printhor-qfplib`'s README).
use core::cmp::Ordering;
use printhor_qfplib::*;

// The functions of micromath are Qfplib's here
use micromath as _;

/// The exponent bits: zero for ±0 and the denormals (zero to Qfplib), all ones for the infinities
/// and the NaNs (infinities to Qfplib)
const EXPONENT: u32 = 0x7F80_0000;

/// The exponent bits of `2^e`
const fn exponent_of(e: i32) -> u32 {
    ((127 + e) as u32) << 23
}

#[inline(always)]
pub fn add(x: f32, y: f32) -> f32 {
    qfp_fadd(x, y)
}

#[inline(always)]
pub fn sub(x: f32, y: f32) -> f32 {
    qfp_fsub(x, y)
}

#[inline(always)]
pub fn mul(x: f32, y: f32) -> f32 {
    qfp_fmul(x, y)
}

#[inline(always)]
pub fn div(x: f32, y: f32) -> f32 {
    qfp_fdiv(x, y)
}

// The comparisons: Qfplib's (−0 equals +0)

#[inline(always)]
pub fn eq(x: f32, y: f32) -> bool {
    qfp_fcmp(x, y) == 0
}

#[inline(always)]
pub fn lt(x: f32, y: f32) -> bool {
    qfp_fcmp(x, y) < 0
}

#[inline(always)]
pub fn le(x: f32, y: f32) -> bool {
    qfp_fcmp(x, y) <= 0
}

#[inline(always)]
pub fn gt(x: f32, y: f32) -> bool {
    qfp_fcmp(x, y) > 0
}

#[inline(always)]
pub fn ge(x: f32, y: f32) -> bool {
    qfp_fcmp(x, y) >= 0
}

/// Always ordered: there is no NaN
#[inline(always)]
pub fn partial_cmp(x: f32, y: f32) -> Option<Ordering> {
    Some(qfp_fcmp(x, y).cmp(&0))
}

#[inline(always)]
pub fn max(x: f32, y: f32) -> f32 {
    if qfp_fcmp(x, y) < 0 { y } else { x }
}

#[inline(always)]
pub fn min(x: f32, y: f32) -> f32 {
    if qfp_fcmp(x, y) > 0 { y } else { x }
}

/// ±0 (or a denormal): a bit test
#[inline(always)]
pub fn is_zero(x: f32) -> bool {
    x.to_bits() & EXPONENT == 0
}

/// `x > 0` (a positive denormal is zero): a bit test
#[inline(always)]
pub fn is_defined_positive(x: f32) -> bool {
    (x.to_bits() as i32) > 0x007F_FFFF
}

/// The square root, correctly rounded: `None` when negative, zero for ±0
#[inline(always)]
pub fn sqrt(x: f32) -> Option<f32> {
    let bits = x.to_bits();
    if bits & EXPONENT == 0 {
        Some(0.0)
    } else if (bits as i32) < 0 {
        None
    } else {
        Some(qfp_fsqrt(x))
    }
}

/// The argument of the trigonometric functions within Qfplib's domain (±128): reduced by whole
/// turns beyond it (a test of the exponent bits on the way)
#[inline(always)]
fn trigonometric(x: f32) -> f32 {
    match x.to_bits() & EXPONENT < exponent_of(7) {
        true => x,
        false => whole_turns_off(x),
    }
}

/// `x − n·2π`, `n` the nearest whole number of turns. Cody-Waite: `n·2π` in two parts, the first
/// one (`6.28125`, 8 significant bits) exact for `|n|` below 2^16, the turns of an `f32` that
/// still has fractional bits
#[cold]
#[inline(never)]
fn whole_turns_off(x: f32) -> f32 {
    const TAU_HI: f32 = 6.28125;
    const TAU_LO: f32 = (core::f64::consts::TAU - 6.28125) as f32;
    // floor(x/2π + ½)
    let n = qfp_int2float(qfp_float2int(qfp_fadd(qfp_fmul(x, 1.0 / core::f32::consts::TAU), 0.5)));
    qfp_fsub(qfp_fsub(x, qfp_fmul(n, TAU_HI)), qfp_fmul(n, TAU_LO))
}

#[inline(always)]
pub fn sin(x: f32) -> f32 {
    qfp_fsin(trigonometric(x))
}

#[inline(always)]
pub fn cos(x: f32) -> f32 {
    qfp_fcos(trigonometric(x))
}

#[inline(always)]
pub fn tan(x: f32) -> f32 {
    qfp_ftan(trigonometric(x))
}

/// The four-quadrant arctangent of `y/x`
#[inline(always)]
pub fn atan2(y: f32, x: f32) -> f32 {
    qfp_fatan2(y, x)
}

/// The arccosine, in [0, π]: `atan2(√((1 − x)(1 + x)), x)` (accurate near ±1, where `1 − x²`
/// cancels). Beyond ±1, that of ±1 (0 or π): there is no NaN
pub fn acos(x: f32) -> f32 {
    let s = qfp_fmul(qfp_fsub(1.0, x), qfp_fadd(1.0, x));
    let s = if is_defined_positive(s) { qfp_fsqrt(s) } else { 0.0 };
    qfp_fatan2(s, x)
}

#[inline(always)]
pub fn ln(x: f32) -> f32 {
    qfp_fln(x)
}

/// `eˣ`. Below −13 (results under 2.3·10⁻⁶) the double precision exponential, rounded (within half
/// an ulp): from −20·ln 2 down, Qfplib's single precision one (release 20240105) is off just below
/// each power of two, where it returns `2^k·(1 + ε)` for `2^k·(1 − ε')`, up to 5·10⁻³ relative
/// (`printhor-qfplib`'s check scans every `f32` around each of them)
#[inline(always)]
pub fn exp(x: f32) -> f32 {
    // x < −13: negative, and greater than 13 in magnitude (a NaN, an infinity to Qfplib, too)
    match (x.to_bits() as i32) < 0 && x.to_bits() & 0x7FFF_FFFF > 13.0f32.to_bits() {
        true => qfp_double2float(qfp_dexp(qfp_float2double(x))),
        false => qfp_fexp(x),
    }
}

/// ±1, the sign of `x` (−0: −1)
#[inline(always)]
pub fn signum(x: f32) -> f32 {
    f32::from_bits(x.to_bits() & 0x8000_0000 | 1.0f32.to_bits())
}

/// From 2^23 (and the infinities) an `f32` is a whole number
#[inline(always)]
fn whole(x: f32) -> bool {
    x.to_bits() & EXPONENT >= exponent_of(23)
}

/// Rounded to the nearest integer, ties away from zero: the truncated value, and one more unit
/// away from zero when the dropped fraction (exact: below 2^23) is a half or more
pub fn round(x: f32) -> f32 {
    if whole(x) {
        return x;
    }
    let truncated = qfp_int2float(qfp_float2int_z(x));
    match qfp_fsub(x, truncated).to_bits() & 0x7FFF_FFFF >= 0.5f32.to_bits() {
        true => qfp_fadd(truncated, signum(x)),
        false => truncated,
    }
}

/// Qfplib's conversion to an integer rounds towards −∞
#[inline(always)]
pub fn floor(x: f32) -> f32 {
    if whole(x) { x } else { qfp_int2float(qfp_float2int(x)) }
}

#[inline(always)]
pub fn ceil(x: f32) -> f32 {
    if whole(x) { x } else { -qfp_int2float(qfp_float2int(-x)) }
}

/// `n` rounded to the nearest `f32`
#[inline(always)]
pub fn from_i64(n: i64) -> f32 {
    qfp_int642float(n)
}

/// Truncated, saturated (an infinity, or a NaN, to the bound of its sign)
#[inline(always)]
pub fn as_i64(x: f32) -> i64 {
    qfp_float2int64_z(x)
}

/// Truncated, `None` out of [−2^31, 2^31)
#[inline(always)]
pub fn to_i32(x: f32) -> Option<i32> {
    let bits = x.to_bits();
    match bits & EXPONENT < exponent_of(31) || bits == (-2_147_483_648.0f32).to_bits() {
        true => Some(qfp_float2int_z(x)),
        false => None,
    }
}

/// Truncated, `None` out of [−2^63, 2^63)
#[inline(always)]
pub fn to_i64(x: f32) -> Option<i64> {
    let bits = x.to_bits();
    match bits & EXPONENT < exponent_of(63) || bits == (-9_223_372_036_854_775_808.0f32).to_bits() {
        true => Some(qfp_float2int64_z(x)),
        false => None,
    }
}

/// `x·2^32` rounded to the nearest integer (ties away from zero), saturated. From `|x| = 2^-9` it
/// is a whole number (an `f32` has 24 significant bits), which Qfplib's conversion gives exactly;
/// below, `|x|·2^33` (under 2^24) rounded down, halved rounding up
#[inline(always)]
pub fn to_q32(x: f32) -> i64 {
    let bits = x.to_bits();
    if bits & EXPONENT >= exponent_of(-9) {
        qfp_float2fix64(x, 32)
    } else {
        let half_units = qfp_float2ufix64(f32::from_bits(bits & 0x7FFF_FFFF), 33);
        let q = (half_units as i64 + 1) >> 1;
        if (bits as i32) < 0 { -q } else { q }
    }
}

/// `q·2^-32`, rounded to the nearest `f32`
#[inline(always)]
pub fn from_q32(q: i64) -> f32 {
    qfp_fix642float(q, 32)
}

/// `x` as an `f64` (exact)
#[inline(always)]
pub fn widen(x: f32) -> f64 {
    qfp_float2double(x)
}

/// `x` rounded to an `f32`
#[inline(always)]
pub fn narrow(x: f64) -> f32 {
    qfp_double2float(x)
}

#[inline(always)]
pub fn dadd(x: f64, y: f64) -> f64 {
    qfp_dadd(x, y)
}

#[inline(always)]
pub fn dmul(x: f64, y: f64) -> f64 {
    qfp_dmul(x, y)
}

#[inline(always)]
pub fn ddiv(x: f64, y: f64) -> f64 {
    qfp_ddiv(x, y)
}
