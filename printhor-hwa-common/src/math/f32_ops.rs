//! The `f32` operations of the f32 backend ([super::Real], `real_f32.rs`): the compiler's. An FPU
//! instruction on a Cortex-M4F, a call to a soft-float routine of compiler-builtins on an MCU
//! without FPU (Cortex-M0+), where the transcendental functions are `micromath`'s approximations
//! (`std`'s on the host).
//!
//! With `float-point-f32-qfplib-impl`, `f32_ops_qfplib.rs` takes its place on the MCU: the same
//! functions, with the routines of Qfplib-M0. All of them `#[inline(always)]`: the code of the
//! operators they wrap.
use micromath::F32Ext;
use num_traits::float::FloatCore;
use num_traits::{ToPrimitive, Zero};

#[inline(always)]
pub fn add(x: f32, y: f32) -> f32 {
    x + y
}

#[inline(always)]
pub fn sub(x: f32, y: f32) -> f32 {
    x - y
}

#[inline(always)]
pub fn mul(x: f32, y: f32) -> f32 {
    x * y
}

#[inline(always)]
pub fn div(x: f32, y: f32) -> f32 {
    x / y
}

#[inline(always)]
pub fn eq(x: f32, y: f32) -> bool {
    x == y
}

#[inline(always)]
pub fn lt(x: f32, y: f32) -> bool {
    x < y
}

#[inline(always)]
pub fn le(x: f32, y: f32) -> bool {
    x <= y
}

#[inline(always)]
pub fn gt(x: f32, y: f32) -> bool {
    x > y
}

#[inline(always)]
pub fn ge(x: f32, y: f32) -> bool {
    x >= y
}

#[inline(always)]
pub fn partial_cmp(x: f32, y: f32) -> Option<core::cmp::Ordering> {
    x.partial_cmp(&y)
}

#[inline(always)]
pub fn max(x: f32, y: f32) -> f32 {
    x.max(y)
}

#[inline(always)]
pub fn min(x: f32, y: f32) -> f32 {
    x.min(y)
}

#[inline(always)]
pub fn is_zero(x: f32) -> bool {
    x.is_zero()
}

/// `x > 0`
#[inline(always)]
pub fn is_defined_positive(x: f32) -> bool {
    x > f32::zero()
}

/// The square root: `None` when negative
#[inline(always)]
pub fn sqrt(x: f32) -> Option<f32> {
    super::sqrt_f32(x)
}

#[inline(always)]
pub fn sin(x: f32) -> f32 {
    x.sin()
}

#[inline(always)]
pub fn cos(x: f32) -> f32 {
    x.cos()
}

#[inline(always)]
pub fn tan(x: f32) -> f32 {
    x.tan()
}

/// The four-quadrant arctangent of `y/x`
#[inline(always)]
pub fn atan2(y: f32, x: f32) -> f32 {
    y.atan2(x)
}

#[inline(always)]
pub fn acos(x: f32) -> f32 {
    x.acos()
}

#[inline(always)]
pub fn ln(x: f32) -> f32 {
    x.ln()
}

#[inline(always)]
pub fn exp(x: f32) -> f32 {
    x.exp()
}

#[inline(always)]
pub fn signum(x: f32) -> f32 {
    F32Ext::signum(x)
}

/// Rounded to the nearest integer, ties away from zero
#[inline(always)]
pub fn round(x: f32) -> f32 {
    FloatCore::round(x)
}

#[inline(always)]
pub fn floor(x: f32) -> f32 {
    FloatCore::floor(x)
}

#[inline(always)]
pub fn ceil(x: f32) -> f32 {
    FloatCore::ceil(x)
}

/// `n` rounded to the nearest `f32` (as `as`)
#[inline(always)]
pub fn from_i64(n: i64) -> f32 {
    n as f32
}

/// Truncated, saturated (as `as`: NaN is 0)
#[inline(always)]
pub fn as_i64(x: f32) -> i64 {
    x as i64
}

/// Truncated, `None` out of the range of `i32`
#[inline(always)]
pub fn to_i32(x: f32) -> Option<i32> {
    x.to_i32()
}

/// Truncated, `None` out of the range of `i64`
#[inline(always)]
pub fn to_i64(x: f32) -> Option<i64> {
    x.to_i64()
}

/// `x·2^32` rounded to the nearest integer (ties away from zero), saturated (NaN is 0)
#[inline(always)]
pub fn to_q32(x: f32) -> i64 {
    FloatCore::round(x * 4_294_967_296.0) as i64
}

/// `q·2^-32`
#[inline(always)]
pub fn from_q32(q: i64) -> f32 {
    q as f32 * (1.0 / 4_294_967_296.0)
}

/// `x` as an `f64` (exact)
#[inline(always)]
pub fn widen(x: f32) -> f64 {
    x as f64
}

/// `x` rounded to an `f32`
#[inline(always)]
pub fn narrow(x: f64) -> f32 {
    x as f32
}

#[inline(always)]
pub fn dadd(x: f64, y: f64) -> f64 {
    x + y
}

#[inline(always)]
pub fn dmul(x: f64, y: f64) -> f64 {
    x * y
}

#[inline(always)]
pub fn ddiv(x: f64, y: f64) -> f64 {
    x / y
}
