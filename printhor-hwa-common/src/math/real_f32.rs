use crate::math;
// The operations on the `f32` values: the compiler's (`f32_ops.rs`), or Qfplib-M0's on the MCU
// (`f32_ops_qfplib.rs`, with `float-point-f32-qfplib-impl`)
use crate::math::f32_ops;

use crate as hwa;
use num_traits::float::FloatCore;


/// Soft-float operation counters (feature `op-count`): a host measuring aid. On a Cortex-M0+
/// without FPU (SKR Mini E3) every float operation is a library call, so their (weighted) count
/// estimates the cost of an algorithm there without flashing it. Zero cost without the feature.
#[cfg(feature = "op-count")]
pub mod op_count {
    use core::sync::atomic::{AtomicU64, Ordering};
    pub const ADD: usize = 0;
    pub const MUL: usize = 1;
    pub const DIV: usize = 2;
    pub const CMP: usize = 3;
    pub const SQRT: usize = 4;
    pub const CBRT: usize = 5;
    pub const CONV: usize = 6;
    pub const MINMAX: usize = 7;
    pub const MISC: usize = 8;
    pub const NAMES: [&str; 9] = ["add", "mul", "div", "cmp", "sqrt", "cbrt", "conv", "minmax", "misc"];
    /// µs per operation on the SKR Mini E3 (64 MHz Cortex-M0+, `M801`, loop overhead removed).
    /// `sqrt` without the comparisons it counts itself
    pub const COST_US: [f64; 9] = [3.07, 3.06, 4.25, 1.0, 16.5, 144.0, 3.0, 1.5, 3.0];
    static COUNTS: [AtomicU64; 9] = [const { AtomicU64::new(0) }; 9];
    #[inline(always)]
    pub fn hit(k: usize) {
        COUNTS[k].fetch_add(1, Ordering::Relaxed);
    }
    pub fn reset() {
        for c in COUNTS.iter() {
            c.store(0, Ordering::Relaxed);
        }
    }
    pub fn get() -> [u64; 9] {
        core::array::from_fn(|i| COUNTS[i].load(Ordering::Relaxed))
    }
    /// Estimated µs on the SKR Mini E3
    pub fn cost_us(c: &[u64; 9]) -> f64 {
        c.iter().zip(COST_US.iter()).map(|(n, w)| *n as f64 * w).sum()
    }
}

#[cfg(feature = "op-count")]
macro_rules! hit {
    ($k:ident) => {
        op_count::hit(op_count::$k)
    };
}
#[cfg(not(feature = "op-count"))]
macro_rules! hit {
    ($k:ident) => {};
}

#[derive(Copy, Clone, Default)]
pub struct Real(pub f32);
pub type RealImpl = f32;

impl Real {
    pub fn new(num: i64, scale: u32) -> Self {
        Self::from_lit(num, scale)
    }

    pub const fn from_inner(num: f32) -> Self {
        Self(num)
    }

    /// Powers of ten that are exact in `f32` (`10^k = 2^k·5^k`, `5^10 < 2^24`): the same values
    /// `powi` produces, without its loop.
    const POW10: [f32; 11] = [1e0, 1e1, 1e2, 1e3, 1e4, 1e5, 1e6, 1e7, 1e8, 1e9, 1e10];

    /// `num / 10^scale`. Hot path (G-code literals, loop counters, µs → s): `scale == 0` is a
    /// plain conversion and small scales use an exact table, bit-identical to `powi`.
    pub fn from_lit(num: i64, scale: u32) -> Self {
        hit!(CONV);
        if scale == 0 {
            return Self(f32_ops::from_i64(num));
        }
        Self(f32_ops::div(f32_ops::from_i64(num), Self::pow10(scale)))
    }

    /// `10^n`: exact from the table, `powi` beyond it
    fn pow10(n: u32) -> f32 {
        match Self::POW10.get(n as usize) {
            Some(p) => *p,
            None => Self(10.0).powi(n as i32).0,
        }
    }

    pub const fn from_f32(num: f32) -> Self {
        Self(num)
    }

    pub fn inner(&self) -> f32 {
        self.0
    }

    pub fn abs(self) -> Self {
        Self(FloatCore::abs(self.0))
    }

    /// `self^x`: exponentiation by squaring, that of `FloatCore::powi` (the same products, so the
    /// same result)
    pub fn powi(self, x: i32) -> Self {
        let mut base = match x < 0 {
            true => f32_ops::div(1.0, self.0),
            false => self.0,
        };
        let mut exp = x.unsigned_abs();
        if exp == 0 {
            return Self::one();
        }
        while exp & 1 == 0 {
            base = f32_ops::mul(base, base);
            exp >>= 1;
        }
        let mut acc = base;
        while exp > 1 {
            exp >>= 1;
            base = f32_ops::mul(base, base);
            if exp & 1 == 1 {
                acc = f32_ops::mul(acc, base);
            }
        }
        Self(acc)
    }

    pub fn recip(self) -> Self {
        hit!(DIV);
        Self(f32_ops::div(1.0, self.0))
    }

    pub const fn zero() -> Self {
        Self(0.0f32)
    }

    pub fn is_zero(&self) -> bool {
        hit!(CMP);
        f32_ops::is_zero(self.0)
    }

    pub const fn epsilon() -> Self {
        crate::math::EPSILON
    }

    pub fn is_negligible(&self) -> bool {
        hit!(CMP);
        f32_ops::lt(FloatCore::abs(self.0), <f32 as FloatCore>::epsilon())
    }

    pub fn is_defined_positive(&self) -> bool {
        hit!(CMP);
        f32_ops::is_defined_positive(self.0)
    }

    pub fn is_positive(&self) -> bool {
        !self.0.is_sign_negative()
    }

    pub const fn one() -> Self {
        Self(1.0f32)
    }

    pub fn round(&self) -> Self {
        hit!(MISC);
        Real(f32_ops::round(self.0))
    }

    pub fn round_dp(&self, decimals: u32) -> Self {
        let s = Self::pow10(decimals);
        Self(f32_ops::div(f32_ops::round(f32_ops::mul(self.0, s)), s))
    }
    /// Round to decimal digits
    pub fn rdp(&self, digits: u32) -> Self {
        self.round_dp(digits)
    }

    pub fn ceil(&self) -> Self {
        hit!(MISC);
        Real(f32_ops::ceil(self.0))
    }

    pub fn floor(&self) -> Self {
        hit!(MISC);
        Real(f32_ops::floor(self.0))
    }

    pub fn to_f64(&self) -> f64 {
        hit!(CONV);
        f32_ops::widen(self.0)
    }

    pub fn to_i32(&self) -> Option<i32> {
        hit!(CONV);
        f32_ops::to_i32(self.0)
    }

    pub fn to_i64(&self) -> Option<i64> {
        hit!(CONV);
        f32_ops::to_i64(self.0)
    }

    /// The value as a Q32 fixed point number (the step executor's DDA): `self·2^32`, rounded to
    /// the nearest integer (ties away from zero), saturated (NaN is 0). The scaling is exact
    pub fn to_q32(&self) -> i64 {
        hit!(CONV);
        f32_ops::to_q32(self.0)
    }

    /// The value of a Q32 fixed point number (`q·2^-32`, see [Self::to_q32])
    pub fn from_q32(q: i64) -> Self {
        hit!(CONV);
        Self(f32_ops::from_q32(q))
    }

    /// Truncated integer part. Never panics: saturates out of range and NaN is 0 (as `as` does)
    pub fn int(&self) -> i64 {
        hit!(CONV);
        f32_ops::as_i64(self.0)
    }

    /// Radians to degrees
    pub fn r2d(&self) -> Real {
        (*self) * hwa::make_real!(180.0) / hwa::math::PI
    }

    /// Degrees to radians
    /// 360 -> 2pi
    /// x ->
    pub fn d2r(&self) -> Real {
        (*self) * hwa::math::PI / hwa::make_real!(180.0)
    }

    pub fn sqrt(self) -> Option<Self> {
        hit!(SQRT);
        let r = f32_ops::sqrt(self.0).map(Real::from_inner);
        if self > math::ZERO && self < math::EPSILON {
            hwa::trace!("Very small sqrt calculation: sqrt({:?}) = {:?} ", self.0, r);
        }
        r
    }

    // cbrt implementation from rust libm
    // Warning: This method deviates too much for large values
    pub fn libm_cbrt(x: f32) -> f32 {
        const B1: u32 = 709958130; /* B1 = (127-127.0/3-0.03306235651)*2**23 */
        const B2: u32 = 642849266; /* B2 = (127-127.0/3-24/3-0.03306235651)*2**23 */

        let x1p24 = f32::from_bits(0x4b800000); // 0x1p24f === 2 ^ 24

        let mut ui: u32 = x.to_bits();
        let mut hx: u32 = ui & 0x7fffffff;

        if hx >= 0x7f800000 {
            /* cbrt(NaN,INF) is itself */
            return f32_ops::add(x, x);
        }

        /* rough cbrt to 5 bits */
        if hx < 0x00800000 {
            /* zero or subnormal? */
            if hx == 0 {
                return x; /* cbrt(+-0) is itself */
            }
            ui = f32_ops::mul(x, x1p24).to_bits();
            hx = ui & 0x7fffffff;
            hx = hx / 3 + B2;
        } else {
            hx = hx / 3 + B1;
        }
        ui &= 0x80000000;
        ui |= hx;

        /*
         * First step Newton iteration
         */
        // The Newton steps are performed in f64 (as libm's cbrtf does): in f32, `t³` and `2x + t³`
        // under/overflow for very small/large magnitudes
        let xd = Wide(f32_ops::widen(x));
        let mut t = Wide(f32_ops::widen(f32::from_bits(ui)));
        let mut r = t * t * t;
        t = t * (xd + xd + r) / (xd + r + r);

        /*
         * Second step Newton iteration
         */
        r = t * t * t;
        t = t * (xd + xd + r) / (xd + r + r);

        f32_ops::narrow(t.0)
    }

    /// Computes the cube root of the argument.
    pub fn cbrt(self) -> Self {
        hit!(CBRT);
        let r = Real::from_inner(Real::libm_cbrt(self.0));
        //let r = Real::from_inner(self.0.cbrt())
        //let r = Real::from_inner(micromath::F32::powf(self.0.into(), micromath::F32::from(1.0f32/3.0f32)).into());
        //hwa::info!("cbrt calculation: cbrt({:?}) = {}", self, r.0);
        r
    }

    pub fn sin(self) -> Self {
        Real(f32_ops::sin(self.0))
    }

    pub fn cos(self) -> Self {
        Real(f32_ops::cos(self.0))
    }

    pub fn tan(self) -> Self {
        Real(f32_ops::tan(self.0))
    }

    /// Computes the four quadrant arctangent of self (y) and other (x) in radians.
    pub fn atan2(self, other: Real) -> Self {
        Real(f32_ops::atan2(self.0, other.0))
    }

    /// Computes the arccosine of a number. Return value is in radians in the range [0, pi] or NaN if the number is outside the range [-1, 1].
    pub fn acos(self) -> Self {
        Real(f32_ops::acos(self.0))
    }

    pub fn ln(self) -> Self {
        Real(f32_ops::ln(self.0))
    }

    pub fn exp(self) -> Self {
        Real(f32_ops::exp(self.0))
    }

    pub fn sign(self) -> Self {
        let s = f32_ops::signum(self.0);
        if f32_ops::is_zero(s) { Real::one() } else { Real(s) }
    }

    pub fn vmin(r1: Option<Real>, r2: Option<Real>) -> Option<Self> {
        let mut m: Option<Real> = None;
        if let Some(x) = r1 {
            m = Some(x);
        }
        if let Some(y) = r2
            && let Some(mr) = &m
            && mr.gt(&y)
        {
            m = Some(y)
        }
        m
    }

    pub fn vmax(r1: Option<Real>, r2: Option<Real>) -> Option<Self> {
        let mut m: Option<Real> = None;
        if let Some(x) = r1 {
            m = Some(x);
        }
        if let Some(y) = r2
            && let Some(mr) = &m
            && mr.lt(&y)
        {
            m = Some(y)
        }
        m
    }
}

/// An `f64` with the backend's operations ([f32_ops]): the Newton steps of [Real::libm_cbrt]
#[derive(Copy, Clone)]
struct Wide(f64);

impl core::ops::Add for Wide {
    type Output = Self;

    #[inline(always)]
    fn add(self, rhs: Self) -> Self {
        Wide(f32_ops::dadd(self.0, rhs.0))
    }
}

impl core::ops::Mul for Wide {
    type Output = Self;

    #[inline(always)]
    fn mul(self, rhs: Self) -> Self {
        Wide(f32_ops::dmul(self.0, rhs.0))
    }
}

impl core::ops::Div for Wide {
    type Output = Self;

    #[inline(always)]
    fn div(self, rhs: Self) -> Self {
        Wide(f32_ops::ddiv(self.0, rhs.0))
    }
}

impl core::ops::Add for Real {
    type Output = Self;

    fn add(self, rhs: Self) -> Self::Output {
        hit!(ADD);
        Real(f32_ops::add(self.0, rhs.0))
    }
}

impl core::ops::AddAssign for Real {
    fn add_assign(&mut self, rhs: Self) {
        hit!(ADD);
        self.0 = f32_ops::add(self.0, rhs.0)
    }
}

impl core::ops::Sub for Real {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self::Output {
        hit!(ADD);
        Real(f32_ops::sub(self.0, rhs.0))
    }
}

impl core::ops::SubAssign for Real {
    fn sub_assign(&mut self, rhs: Self) {
        hit!(ADD);
        self.0 = f32_ops::sub(self.0, rhs.0)
    }
}

impl core::ops::Mul for Real {
    type Output = Self;

    fn mul(self, rhs: Self) -> Self::Output {
        hit!(MUL);
        Real(f32_ops::mul(self.0, rhs.0))
    }
}

impl core::ops::MulAssign for Real {
    fn mul_assign(&mut self, rhs: Self) {
        hit!(MUL);
        self.0 = f32_ops::mul(self.0, rhs.0)
    }
}

impl core::ops::Div for Real {
    type Output = Self;

    fn div(self, rhs: Self) -> Self::Output {
        hit!(DIV);
        Real(f32_ops::div(self.0, rhs.0))
    }
}

impl core::ops::DivAssign for Real {
    fn div_assign(&mut self, rhs: Self) {
        hit!(DIV);
        self.0 = f32_ops::div(self.0, rhs.0)
    }
}

// The comparisons follow IEEE 754 (NaN unordered, -0 equal to +0); `Ord` is the total order
// (`total_cmp`), for sorting and clamping: on purpose, `partial_cmp` is not `Some(cmp)`
#[allow(clippy::non_canonical_partial_ord_impl)]
impl PartialOrd<Self> for Real {
    fn partial_cmp(&self, other: &Self) -> Option<core::cmp::Ordering> {
        hit!(CMP);
        f32_ops::partial_cmp(self.0, other.0)
    }

    fn lt(&self, other: &Self) -> bool {
        hit!(CMP);
        f32_ops::lt(self.0, other.0)
    }

    fn le(&self, other: &Self) -> bool {
        hit!(CMP);
        f32_ops::le(self.0, other.0)
    }

    fn gt(&self, other: &Self) -> bool {
        hit!(CMP);
        f32_ops::gt(self.0, other.0)
    }

    fn ge(&self, other: &Self) -> bool {
        hit!(CMP);
        f32_ops::ge(self.0, other.0)
    }
}

impl PartialEq<Self> for Real {
    fn eq(&self, other: &Self) -> bool {
        hit!(CMP);
        f32_ops::eq(self.0, other.0)
    }
}

impl Eq for Real {}

impl Ord for Real {
    fn cmp(&self, other: &Self) -> core::cmp::Ordering {
        hit!(CMP);
        self.0.total_cmp(&other.0)
    }

    fn max(self, other: Self) -> Self
    where
        Self: Sized,
    {
        hit!(MINMAX);
        Real(f32_ops::max(self.0, other.0))
    }

    fn min(self, other: Self) -> Self
    where
        Self: Sized,
    {
        hit!(MINMAX);
        Real(f32_ops::min(self.0, other.0))
    }

    fn clamp(self, min: Self, max: Self) -> Self
    where
        Self: Sized,
        Self: PartialOrd,
    {
        hit!(MINMAX);
        hit!(MINMAX);
        // Not f32::clamp: its (formatted) assert links core's float formatting
        Real(f32_ops::min(f32_ops::max(self.0, min.0), max.0))
    }
}

impl core::ops::Neg for Real {
    type Output = Self;

    fn neg(self) -> Self::Output {
        Real(self.0.neg())
    }
}

impl core::fmt::Debug for Real {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let mut buffer = [0u8; 24];
        f.write_str(format_f32(self.0, &mut buffer))
    }
}

/// Writes `x` as ryu does (`80.0`, `0.1`, `-1.5`, `1e-7`, `NaN`, `inf`), without its code and
/// tables (~4 KB of flash): the shortest decimal that reads back as `x`, found with exact integer
/// arithmetic on the mantissa.
///
/// Identical to ryu for every value in [1e-4, 1e13) and for every decimal of up to 7 significant
/// digits (any value typed in a G-code) from 1e-6. Below 1e-4 it may write fewer digits (12
/// decimals at most) and the scientific form (below 1e-6 or from 1e13) is approximate (7 digits).
fn format_f32(x: f32, buf: &mut [u8; 24]) -> &str {
    let mut w = Writer { buf: &mut buf[..], len: 0 };
    write_f32(x, &mut w);
    let len = w.len;
    core::str::from_utf8(&buf[..len]).unwrap_or("")
}

fn write_f32(x: f32, w: &mut Writer<'_>) {
    let bits = x.to_bits();
    if x.is_nan() {
        w.push(b"NaN");
        return;
    }
    if bits >> 31 != 0 {
        w.push(b"-");
    }
    let (exp_bits, frac) = (((bits >> 23) & 0xFF) as i32, (bits & 0x007F_FFFF) as u64);
    if exp_bits == 0xFF {
        w.push(b"inf");
        return;
    }
    if exp_bits == 0 && frac == 0 {
        w.push(b"0.0");
        return;
    }
    // |x| = m·2^e2, m < 2^24
    let (m, e2) = if exp_bits == 0 { (frac, -149) } else { (frac | 0x0080_0000, exp_bits - 150) };
    let abs = f32::from_bits(bits & 0x7FFF_FFFF);
    if abs < 1e-6 || abs >= 1e13 {
        // Scientific (ryu does it out of this range). The 7 digits are approximate here
        let (mut y, mut exp10) = (abs, 0i32);
        while y >= 10.0 {
            y /= 10.0;
            exp10 += 1;
        }
        while y < 1.0 {
            y *= 10.0;
            exp10 -= 1;
        }
        let mut n = (y * 1e6 + 0.5) as u64;
        if n >= 10_000_000 {
            n /= 10;
            exp10 += 1;
        }
        w.decimal(n, 6, false);
        w.push(b"e");
        if exp10 < 0 {
            w.push(b"-");
        }
        w.decimal(exp10.unsigned_abs() as u64, 0, false);
        return;
    }
    // n = round(|x|·10^p) with 7 significant digits (fewer when the integer part is longer)
    let scaled = |p: u32| -> u64 {
        let v = m * 10u64.pow(p);
        if e2 >= 0 {
            v << e2
        } else {
            let s = (-e2) as u32;
            if s >= 64 { 0 } else { (v + (1u64 << (s - 1))) >> s }
        }
    };
    // Digits of the integer part (truncated)
    let int_part = if e2 >= 0 { m << e2 } else if e2 > -64 { m >> -e2 } else { 0 };
    let int_digits = digits(int_part);
    if e2 >= 0 {
        // An integer (|x| >= 2^23): its shortest form that reads back as `x` (within half an
        // ulp; a quarter below a power of two), padded with zeros
        let half_ulp = (1u64 << e2) / if m == 0x0080_0000 { 4 } else { 2 };
        let mut j = int_digits - 1;
        loop {
            // NonZero: the divisions have no panic path
            let unit = core::num::NonZeroU64::new(10u64.pow(j)).unwrap_or(core::num::NonZeroU64::MIN);
            let c = (int_part + unit.get() / 2) / unit;
            let diff = (c * unit.get()).abs_diff(int_part);
            if j == 0 || diff < half_ulp || (diff == half_ulp && m & 1 == 0) {
                w.decimal(c, 0, false);
                for _ in 0..j {
                    w.push(b"0");
                }
                w.push(b".0");
                return;
            }
            j -= 1;
        }
    }
    // n = round(|x|·10^p) with the 9 significant digits that tell any two f32 apart. |x| < 1:
    // as many more decimals as leading zeros, 12 at most (m·10^12 < 2^64), so 7 digits at 1e-6
    let mut p = 9 - int_digits;
    let mut n = scaled(p);
    while int_digits == 0 && n < 100_000_000 && p < 12 {
        p += 1;
        n = scaled(p);
    }
    if e2 < 0 {
        // The shortest decimal (then the nearest) that reads back as `x`: within half an ulp of
        // it (a quarter below a power of two). In units of 2^e2/10^p: x is `xs`, an ulp `10^p`
        let (s, xs) = ((-e2) as u32, m * 10u64.pow(p));
        let half_ulp = 10u64.pow(p) / if m == 0x0080_0000 { 4 } else { 2 };
        let floor_n = if s < 64 { xs >> s } else { 0 };
        for j in (1..=p.min(8)).rev() {
            // NonZero: the divisions have no panic path
            let unit = core::num::NonZeroU64::new(10u64.pow(j)).unwrap_or(core::num::NonZeroU64::MIN);
            let dist = |c: u64| {
                let v = c * unit.get();
                v.checked_shl(s).filter(|w| w >> s == v).map(|w| w.abs_diff(xs))
            };
            // The two candidates around x: floor(x / unit) and the next one (ties to even, as ryu)
            let lo = floor_n / unit;
            let (c, diff) = match (dist(lo), dist(lo + 1)) {
                (Some(d_lo), Some(d_hi)) if d_hi < d_lo || (d_hi == d_lo && lo & 1 == 1) => (lo + 1, d_hi),
                (Some(d_lo), _) => (lo, d_lo),
                (None, _) => continue,
            };
            if diff < half_ulp || (diff == half_ulp && m & 1 == 0) {
                w.decimal(c, p - j, true);
                return;
            }
        }
    }
    w.decimal(n, p, true);
}

fn digits(mut v: u64) -> u32 {
    let mut d = 0;
    while v > 0 {
        v /= 10;
        d += 1;
    }
    d
}

struct Writer<'a> {
    buf: &'a mut [u8],
    len: usize,
}

impl Writer<'_> {
    fn push(&mut self, s: &[u8]) {
        for &b in s {
            if let Some(slot) = self.buf.get_mut(self.len) {
                *slot = b;
                self.len += 1;
            }
        }
    }

    /// `n / 10^p`, then the decimals of `n % 10^p` without trailing zeros. With `dot0`, a zero
    /// fraction is written as `.0` (else nothing)
    fn decimal(&mut self, n: u64, p: u32, dot0: bool) {
        // Written backwards (from the last digit), without indexing (no panic paths)
        let mut tmp = [0u8; 21];
        let mut i = tmp.len();
        let mut put = |b: u8| {
            if let Some(slot) = i.checked_sub(1).and_then(|k| tmp.get_mut(k)) {
                *slot = b;
                i -= 1;
            }
        };
        let mut v = n;
        let mut pos = 0;
        let mut significant = false;
        while v > 0 || pos <= p {
            let d = (v % 10) as u8;
            v /= 10;
            // The trailing zeros of the fraction are dropped
            if pos >= p || significant || d != 0 {
                significant |= pos < p;
                put(b'0' + d);
            }
            pos += 1;
            if pos == p && significant {
                put(b'.');
            }
        }
        self.push(tmp.get(i..).unwrap_or(&[]));
        if !significant && dot0 {
            self.push(b".0");
        }
    }
}

#[cfg(test)]
mod format_tests {
    use super::format_f32;

    fn fmt(x: f32) -> std::string::String {
        let mut b = [0u8; 24];
        std::string::String::from(format_f32(x, &mut b))
    }

    #[test]
    fn as_ryu() {
        // 302/1024 (0.294921875) and 354/1024 (0.345703125): exact ties of the shortest decimal
        for (x, s) in [
            (0.0, "0.0"), (-0.0, "-0.0"), (80.0, "80.0"), (0.1, "0.1"), (-1.5, "-1.5"),
            (21.73, "21.73"), (0.001, "0.001"), (1e-5, "0.00001"), (123456.7, "123456.7"),
            (9999999.0, "9999999.0"), (16777216.0, "16777216.0"), (1e12, "1000000000000.0"),
            (1.0 / 3.0, "0.33333334"), (302.0 / 1024.0, "0.29492188"), (354.0 / 1024.0, "0.34570312"),
            (1e-7, "1e-7"), (1.5e20, "1.5e20"), (f32::NAN, "NaN"), (f32::INFINITY, "inf"),
            (f32::NEG_INFINITY, "-inf"),
        ] {
            assert_eq!(fmt(x), s, "{:e}", x);
        }
    }

    /// In [1e-4, 1e13): reads back as `x` and it is as short as std's Debug (which also writes
    /// the shortest decimal, but breaks exact ties up where ryu breaks them to even)
    #[test]
    fn shortest_round_trip() {
        let digits = |s: &str| s.bytes().filter(|b| b.is_ascii_digit()).count();
        let mut bits = 1e-4f32.to_bits();
        while bits < 1e13f32.to_bits() {
            let x = f32::from_bits(bits);
            let (got, std_fmt) = (fmt(x), std::format!("{:?}", x));
            assert_eq!(got.parse::<f32>(), Ok(x), "{}", got);
            assert_eq!(digits(&got), digits(&std_fmt), "{} {}", got, std_fmt);
            assert_eq!(fmt(-x), std::format!("-{}", got));
            bits += 9973;
        }
    }
}

#[cfg(feature = "with-defmt")]
impl defmt::Format for Real {
    fn format(&self, _f: defmt::Formatter) {
        defmt::write!(_f, "{}", self.0);
    }
}
