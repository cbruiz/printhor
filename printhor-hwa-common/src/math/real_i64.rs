//! The 64-bit fixed point backend (`fixed-point-i64-impl`): `Real` is a Q31.32 number, a signed
//! 64-bit integer counting 2^-32 units (±2^31, with a resolution of 2.3e-10). No floating point is
//! used: on an MCU without an FPU it is integer arithmetic only.
//!
//! Built for speed on 32-bit MCUs, the Cortex-M0+ (no hardware division, no 32×32→64 product)
//! included:
//! - The products are four 32×32→64 products (UMULL on a Cortex-M3+), not a generic 128-bit one.
//! - The quotients are a 64-bit division when the dividend allows it, a 128-by-64 one otherwise.
//! - The square and cube roots are division-free (Newton iterations of the inverse root, from a
//!   polynomial seed, products only); the square root is then corrected to the nearest unit.
//! - The circular functions, the exponential and the logarithm are polynomials (the arctangent
//!   a division-free CORDIC), evaluated in Q2.61 (±4, 2^-61): their rounding stays far below the
//!   resolution of the result.
//!
//! Like a float (and unlike the integer operators), the arithmetic never panics: it saturates at
//! ±2^31, where a float would go to infinity, and a division by zero gives the bound of the sign of
//! the dividend (zero for 0/0). The products and quotients are rounded to the nearest unit (ties
//! away from zero, so that f(-x) = -f(x)): the `fixed` operators truncate them, which accumulates a
//! bias, and panic on overflow.
use core::cmp::Ordering;
use core::fmt;
use core::ops::{Add, AddAssign, Div, DivAssign, Mul, MulAssign, Neg, Sub, SubAssign};

use fixed::FixedI64;
use fixed::types::extra::U32;

use crate::math;

/// Q31.32 signed fixed-point representation.
pub type RealImpl = FixedI64<U32>;

/// Fixed-point Real implementation.
///
/// All arithmetic is performed using Q31.32 (see the module documentation).
#[derive(Copy, Clone, Default)]
pub struct Real(pub RealImpl);

// -------------------------------------------------------------------------------------------------
// Integer kernels
// -------------------------------------------------------------------------------------------------

/// The fractional bits of a value
const FRAC: u32 = 32;
/// 1 (bits)
const ONE: i64 = 1 << FRAC;
/// The fractional bits of the internal precision of the functions: Q2.61 (±4)
const F61: u32 = 61;
/// 1 in Q2.61
const ONE61: i64 = 1 << F61;

/// π (bits, rounded)
const PI_RAW: i64 = 13_493_037_705;
/// 2π (bits, rounded)
const TWO_PI_RAW: i64 = 26_986_075_409;
/// 1/ln 2 (bits, rounded)
const INV_LN_2_RAW: i64 = 6_196_328_019;
/// 21.48: the largest argument of [Real::exp] computed (exp(21.48) = 2.13e9, below the maximum
/// 2^31 = exp(21.4876)). Above it, saturated
const EXP_MAX_RAW: i64 = 92_255_897_518;
/// -33·ln 2: below it, [Real::exp] is less than half a unit (2^-33), zero
const EXP_MIN_RAW: i64 = -98_242_467_570;

/// π/4, π/2, 3π/4 in Q2.61
const PI_4_61: i64 = 1_811_004_864_519_280_711;
const PI_2_61: i64 = 3_622_009_729_038_561_421;
const PI3_4_61: i64 = 5_433_014_593_557_842_132;
/// ln 2, √2, 1/3 in Q2.61
const LN_2_61: i64 = 1_598_288_580_650_331_957;
const SQRT_2_61: i64 = 3_260_954_456_333_195_553;
const THIRD_61: i64 = 768_614_336_404_564_651;
/// ∛2^s, s = 0, 1, 2 in Q2.61
const CBRT_2S_61: [i64; 3] = [ONE61, 2_905_180_145_061_270_980, 3_660_297_618_499_336_453];

/// sin r = r + r³·(S[0] + r²·(S[1] + ...)): -1/3!, 1/5!, ... 1/11! (|r| ≤ π/4: the next term
/// is below 3.3e-12)
const SIN_61: [i64; 5] = [-384_307_168_202_282_325, 19_215_358_410_114_116, -457_508_533_574_146, 6_354_285_188_530, -57_766_228_987];
/// cos r = 1 + r²·(C[0] + r²·(C[1] + ...)): -1/2!, 1/4!, ... 1/12! (|r| ≤ π/4: the next term is
/// below 2.4e-13)
const COS_61: [i64; 6] = [-1_152_921_504_606_846_976, 96_076_792_050_570_581, -3_202_559_735_019_019, 57_188_566_696_768, -635_428_518_853, 4_813_852_416];
/// exp r = 1 + r·(E[0] + r·(E[1] + ...)): 1/1!, ... 1/12! (|r| ≤ ln 2 / 2: the next term is below
/// 1.8e-16)
const EXP_61: [i64; 12] = [
    2_305_843_009_213_693_952,
    1_152_921_504_606_846_976,
    384_307_168_202_282_325,
    96_076_792_050_570_581,
    19_215_358_410_114_116,
    3_202_559_735_019_019,
    457_508_533_574_146,
    57_188_566_696_768,
    6_354_285_188_530,
    635_428_518_853,
    57_766_228_987,
    4_813_852_416,
];
/// ln m = z·(L[0] + z²·(L[1] + ...)), z = (m - 1)/(m + 1): 2/1, 2/3, ... 2/21 (|z| ≤ 0.1716:
/// the next term is below 1e-17)
const LN_61: [i64; 11] = [
    4_611_686_018_427_387_904,
    1_537_228_672_809_129_301,
    922_337_203_685_477_581,
    658_812_288_346_769_701,
    512_409_557_603_043_100,
    419_244_183_493_398_900,
    354_745_078_340_568_300,
    307_445_734_561_825_860,
    271_275_648_142_787_524,
    242_720_316_759_336_205,
    219_604_096_115_589_900,
];
/// atan 2^-i, i = 0..35, in Q2.61: the CORDIC steps of [Real::atan2] (after the last one, the
/// angle left is below atan 2^-34, a quarter of a unit)
const ATAN_61: [i64; 35] = [
    1_811_004_864_519_280_711,
    1_069_098_597_953_152_948,
    564_882_337_777_596_249,
    286_743_094_836_456_889,
    143_927_976_672_616_092,
    72_034_151_524_184_357,
    36_025_865_417_378_411,
    18_014_032_019_027_246,
    9_007_153_442_175_927,
    4_503_593_900_760_542,
    2_251_799_097_857_775,
    1_125_899_817_364_151,
    562_949_942_236_502,
    281_474_975_312_555,
    140_737_488_180_565,
    70_368_744_155_819,
    35_184_372_086_101,
    17_592_186_044_075,
    8_796_093_022_165,
    4_398_046_511_099,
    2_199_023_255_551,
    1_099_511_627_776,
    549_755_813_888,
    274_877_906_944,
    137_438_953_472,
    68_719_476_736,
    34_359_738_368,
    17_179_869_184,
    8_589_934_592,
    4_294_967_296,
    2_147_483_648,
    1_073_741_824,
    536_870_912,
    268_435_456,
    134_217_728,
];
/// The seeds of the inverse roots, quadratic fits (Q2.61, highest degree first): m^(-1/3) for m in
/// [1, 2) (relative error 1.8e-3), w^(-1/2) for w in [1, 2) and in [2, 4) (3.3e-3)
const RCBRT_SEED_61: [i64; 3] = [214_574_510_090_377_440, -1_112_173_407_876_215_680, 3_199_303_518_317_175_808];
const RSQRT_SEED_1_61: [i64; 3] = [341_684_774_667_755_008, -1_688_035_586_392_877_312, 3_645_075_176_283_911_680];
const RSQRT_SEED_2_61: [i64; 3] = [60_401_903_502_804_096, -596_810_716_138_507_904, 2_577_457_365_348_861_440];

/// |a|·|b|: its (high, low) 64-bit halves, from four 32×32→64 products (UMULL on a Cortex-M3+; a
/// u128 product would be a generic 128×128 multiplication)
#[inline(always)]
const fn wide_mul(a: u64, b: u64) -> (u64, u64) {
    let (a0, a1) = (a & 0xFFFF_FFFF, a >> 32);
    let (b0, b1) = (b & 0xFFFF_FFFF, b >> 32);
    let p00 = a0 * b0;
    let p01 = a0 * b1;
    let p10 = a1 * b0;
    let p11 = a1 * b1;
    // Below 3·2^32
    let mid = (p00 >> 32) + (p01 & 0xFFFF_FFFF) + (p10 & 0xFFFF_FFFF);
    (p11 + (p01 >> 32) + (p10 >> 32) + (mid >> 32), (p00 & 0xFFFF_FFFF) | (mid << 32))
}

/// A magnitude with its sign, saturated (-2^63 is the minimum)
#[inline(always)]
const fn signed(magnitude: u64, negative: bool) -> i64 {
    match negative {
        true if magnitude > 1 << 63 => i64::MIN,
        true => (magnitude as i64).wrapping_neg(),
        false if magnitude > i64::MAX as u64 => i64::MAX,
        false => magnitude as i64,
    }
}

/// The bound of a sign
#[inline(always)]
const fn bound(negative: bool) -> i64 {
    match negative {
        true => i64::MIN,
        false => i64::MAX,
    }
}

/// a·b / 2^shift, rounded to the nearest (ties away from zero), saturated. 1 ≤ shift ≤ 63
#[inline(always)]
const fn mul_shift(a: i64, b: i64, shift: u32) -> i64 {
    let negative = (a < 0) != (b < 0);
    let (hi, lo) = wide_mul(a.unsigned_abs(), b.unsigned_abs());
    let (lo, carry) = lo.overflowing_add(1 << (shift - 1));
    // The product is at most 2^126: no carry out of the high half
    let hi = hi + carry as u64;
    if hi >> shift != 0 {
        return bound(negative);
    }
    signed((hi << (64 - shift)) | (lo >> shift), negative)
}

/// A product in Q2.61
#[inline(always)]
const fn mul61(a: i64, b: i64) -> i64 {
    mul_shift(a, b, F61)
}

/// a·2^shift / b, rounded to the nearest (ties away from zero), saturated. A division by zero gives
/// the bound of the sign of the dividend (0/0 zero). shift ≤ 62
#[inline]
const fn div_shift(a: i64, b: i64, shift: u32) -> i64 {
    if b == 0 {
        return match a {
            0 => 0,
            _ => bound(a < 0),
        };
    }
    let negative = (a < 0) != (b < 0);
    let (ua, ub) = (a.unsigned_abs(), b.unsigned_abs());
    let q = if ua < 1 << (63 - shift) {
        // The shifted dividend and the half divisor below 2^63 each: a 64-bit division
        ((ua << shift) + ub / 2) / ub
    } else {
        let q = (((ua as u128) << shift) + (ub / 2) as u128) / ub as u128;
        match q > u64::MAX as u128 {
            true => u64::MAX,
            false => q as u64,
        }
    };
    signed(q, negative)
}

/// A Q2.61 value in Q31.32 bits, rounded to the nearest (ties away from zero)
#[inline(always)]
const fn q61_to_q32(x61: i64) -> i64 {
    signed((x61.unsigned_abs() + (1 << (F61 - FRAC - 1))) >> (F61 - FRAC), x61 < 0)
}

/// A positive Q2.61 value times 2^k in Q31.32 bits, rounded to the nearest, saturated
#[inline(always)]
const fn scale_to_q32(x61: i64, k: i32) -> i64 {
    let shift = (F61 - FRAC) as i32 - k;
    if shift > 63 {
        0
    } else if shift > 0 {
        (x61 + (1 << (shift - 1))) >> shift
    } else if x61 > i64::MAX >> -shift {
        i64::MAX
    } else {
        x61 << -shift
    }
}

/// A polynomial in x by Horner's rule, in Q2.61: c[0] + x·(c[1] + x·(...))
#[inline(always)]
fn horner61(coefficients: &[i64], x: i64) -> i64 {
    let mut p = 0;
    for c in coefficients.iter().rev() {
        p = c.saturating_add(mul61(x, p));
    }
    p
}

/// A positive value (bits) as m·2^k, m in [1, 2) in Q2.61. `n > 0`
#[inline(always)]
const fn normalize(n: u64) -> (i64, i32) {
    let k = 63 - n.leading_zeros() as i32;
    let m = match k <= F61 as i32 {
        true => n << (F61 as i32 - k),
        false => n >> (k - F61 as i32),
    };
    (m as i64, k - FRAC as i32)
}

/// mantissa·2^(exponent - fraction_bits) as Q31.32 bits, rounded to the nearest (ties away from
/// zero), saturated: a finite non zero float
const fn float_parts_to_bits(negative: bool, exponent: i32, mantissa: u64, fraction_bits: u32) -> i64 {
    let shift = exponent - fraction_bits as i32 + FRAC as i32;
    let magnitude = if shift >= 0 {
        if shift > 63 || mantissa > u64::MAX >> shift {
            u64::MAX
        } else {
            mantissa << shift
        }
    } else if shift < -63 {
        0
    } else {
        // mantissa < 2^53 and the half unit at most 2^62: no overflow
        (mantissa + (1 << (-shift - 1))) >> -shift
    };
    signed(magnitude, negative)
}

impl Real {
    /// The value of the given bits (units of 2^-32)
    pub const fn from_bits(bits: i64) -> Self {
        Self(RealImpl::from_bits(bits))
    }

    /// The bits of the value (units of 2^-32)
    pub const fn to_bits(self) -> i64 {
        self.0.to_bits()
    }

    pub const fn from_inner(value: RealImpl) -> Self {
        Self(value)
    }

    pub const fn from_fixed(value: RealImpl) -> Self {
        Self(value)
    }

    /// The nearest value of a float (ties away from zero), const and without float operations
    /// (the bits of the float). Saturated out of range (the infinities too); NaN is zero.
    pub const fn from_f32(value: f32) -> Self {
        let bits = value.to_bits();
        let negative = bits >> 31 != 0;
        let biased = ((bits >> 23) & 0xFF) as i32;
        let fraction = (bits & 0x7F_FFFF) as u64;
        match biased {
            0xFF if fraction != 0 => Self::zero(),
            0xFF => Self::from_bits(bound(negative)),
            // Zero, and the subnormals (below 1.2e-38): zero
            0 => Self::zero(),
            _ => Self::from_bits(float_parts_to_bits(negative, biased - 127, fraction | 1 << 23, 23)),
        }
    }

    /// The nearest value of a float (ties away from zero), const and without float operations
    /// (the bits of the float). Saturated out of range (the infinities too); NaN is zero.
    pub const fn from_f64(value: f64) -> Self {
        let bits = value.to_bits();
        let negative = bits >> 63 != 0;
        let biased = ((bits >> 52) & 0x7FF) as i32;
        let fraction = bits & 0xF_FFFF_FFFF_FFFF;
        match biased {
            0x7FF if fraction != 0 => Self::zero(),
            0x7FF => Self::from_bits(bound(negative)),
            0 => Self::zero(),
            _ => Self::from_bits(float_parts_to_bits(negative, biased - 1023, fraction | 1 << 52, 52)),
        }
    }

    pub fn new(num: i64, scale: u32) -> Self {
        Self::from_lit(num, scale)
    }

    /// `num / 10^scale`, rounded to the nearest, without floating point. Saturated out of range.
    /// Hot path (the G-code literals): a 64-bit division for the usual ones
    pub fn from_lit(num: i64, scale: u32) -> Self {
        let magnitude = num.unsigned_abs();
        if scale == 0 {
            return match magnitude > 1 << 31 {
                true => Self::from_bits(bound(num < 0)),
                false => Self::from_bits(signed(magnitude << FRAC, num < 0)),
            };
        }
        if scale <= 18 && magnitude < 1 << 31 {
            // magnitude·2^32 < 2^63 and 10^18/2 < 2^63: a 64-bit division
            let d = 10u64.pow(scale);
            return Self::from_bits(signed(((magnitude << FRAC) + d / 2) / d, num < 0));
        }
        // 10^38 is the largest power of ten of an i128. With more digits, |num| / 10^scale is below
        // 9.3e18 / 1e39, far below the resolution
        if scale > 38 {
            return Self::zero();
        }
        let d = 10u128.pow(scale);
        let q = (((magnitude as u128) << FRAC) + d / 2) / d;
        Self::from_bits(match q > u64::MAX as u128 {
            true => bound(num < 0),
            false => signed(q as u64, num < 0),
        })
    }

    pub fn inner(&self) -> RealImpl {
        self.0
    }

    /// Exact up to the 53 bits of a f64 (the integer to float conversion), then scaled exactly
    pub fn to_f64(&self) -> f64 {
        self.to_bits() as f64 * (1.0 / ONE as f64)
    }

    /// The value as a Q32 fixed point number (the step executor's DDA): its bits, exact
    #[inline(always)]
    pub const fn to_q32(&self) -> i64 {
        self.to_bits()
    }

    /// The value of a Q32 fixed point number: its bits, exact
    #[inline(always)]
    pub const fn from_q32(q: i64) -> Self {
        Self::from_bits(q)
    }

    /// The integer part (truncated towards zero), if it fits
    pub fn to_i32(&self) -> Option<i32> {
        i32::try_from(self.int()).ok()
    }

    /// The integer part (truncated towards zero): always fits
    pub fn to_i64(&self) -> Option<i64> {
        Some(self.int())
    }

    /// Truncated integer part (towards zero, as the float backends: the integer division of the
    /// bits, not their shift, which would round towards −∞).
    pub fn int(&self) -> i64 {
        self.to_bits() / ONE
    }

    pub const fn zero() -> Self {
        Self(RealImpl::ZERO)
    }

    pub const fn one() -> Self {
        Self(RealImpl::ONE)
    }

    pub const fn epsilon() -> Self {
        crate::math::EPSILON
    }

    pub fn is_zero(&self) -> bool {
        self.to_bits() == 0
    }

    pub fn is_negligible(&self) -> bool {
        self.to_bits().unsigned_abs() < crate::math::EPSILON.to_bits() as u64
    }

    pub fn is_defined_positive(&self) -> bool {
        self.to_bits() > 0
    }

    pub fn is_positive(&self) -> bool {
        self.to_bits() >= 0
    }

    /// The absolute value (saturated: the minimum gives the maximum)
    pub fn abs(self) -> Self {
        Self::from_bits(self.to_bits().saturating_abs())
    }

    pub fn recip(self) -> Self {
        Self::from_bits(div_shift(ONE, self.to_bits(), FRAC))
    }

    /// Integer exponentiation using binary exponentiation.
    pub fn powi(self, exponent: i32) -> Self {
        let mut n = exponent.unsigned_abs();
        let mut base = self.to_bits();
        let mut result = ONE;
        while n != 0 {
            if n & 1 != 0 {
                result = mul_shift(result, base, FRAC);
            }
            n >>= 1;
            if n != 0 {
                base = mul_shift(base, base, FRAC);
            }
        }
        match exponent < 0 {
            true => Self::from_bits(div_shift(ONE, result, FRAC)),
            false => Self::from_bits(result),
        }
    }

    /// The nearest integer, half away from zero
    pub fn round(&self) -> Self {
        Self(self.0.saturating_round())
    }

    pub fn floor(&self) -> Self {
        Self(self.0.saturating_floor())
    }

    pub fn ceil(&self) -> Self {
        Self(self.0.saturating_ceil())
    }

    /// Decimal rounding using integer arithmetic: to the nearest multiple of 10^-decimals (half
    /// away from zero), then to the nearest unit.
    ///
    /// Supports 0..=18 decimal digits (more: unchanged, the resolution is 2.3e-10).
    pub fn round_dp(&self, decimals: u32) -> Self {
        if decimals > 18 {
            return *self;
        }
        let bits = self.to_bits();
        let negative = bits < 0;
        let scale = 10u128.pow(decimals);
        // |bits|·10^18 < 2^63·2^60, steps < 2^31·2^60 and steps·2^32 < 2^123: all fit
        let steps = ((bits.unsigned_abs() as u128) * scale + (1 << (FRAC - 1))) >> FRAC;
        let q = ((steps << FRAC) + scale / 2) / scale;
        Self::from_bits(signed(q as u64, negative))
    }

    pub fn rdp(&self, digits: u32) -> Self {
        self.round_dp(digits)
    }

    /// Radians to degrees.
    pub fn r2d(&self) -> Real {
        *self * Real::from_lit(180, 0) / math::PI
    }

    /// Degrees to radians.
    pub fn d2r(&self) -> Real {
        *self * math::PI / Real::from_lit(180, 0)
    }

    /// Square root, rounded to the nearest unit. `None` for a negative value.
    ///
    /// Division-free: value = w·4^p with w in [1, 4); y = 1/√w by Newton (y·(3 - w·y²)/2, three
    /// steps from a 3.3e-3 seed: 1.6e-5, 3.9e-10, 2.3e-19); √w = w·y. The result is then corrected
    /// to the nearest unit (r² - r < bits·2^32 ≤ r² + r)
    pub fn sqrt(self) -> Option<Self> {
        let bits = self.to_bits();
        if bits <= 0 {
            return match bits {
                0 => Some(Self::zero()),
                _ => None,
            };
        }
        let n = bits as u64;
        let (m, e) = normalize(n);
        // An even exponent: w in [1, 2) or [2, 4)
        let (w, e, seed) = match e & 1 {
            0 => (m, e, &RSQRT_SEED_1_61),
            _ => (m << 1, e - 1, &RSQRT_SEED_2_61),
        };
        let mut y = mul61(mul61(seed[0], w) + seed[1], w) + seed[2];
        for _ in 0..3 {
            let t = mul61(w, mul61(y, y));
            y = mul61(y, (3 * ONE61 - t) >> 1);
        }
        let root = scale_to_q32(mul61(w, y), e / 2) as u64;
        // To the nearest: the target is bits·2^32 (< 2^95)
        let target = (n as u128) << FRAC;
        let (hi, lo) = wide_mul(root, root);
        let square = ((hi as u128) << 64) | lo as u128;
        let root = if target > square + root as u128 {
            root + 1
        } else if target <= square - root as u128 && root > 0 {
            root - 1
        } else {
            root
        };
        Some(Self::from_bits(root as i64))
    }

    /// Cube root (within one unit), with the sign of the value.
    ///
    /// Division-free: |value| = m·2^(3q + s), m in [1, 2); r = m^(-1/3) by Newton (r·(4 - m·r³)/3,
    /// three steps from a 1.8e-3 seed: 6.5e-6, 8.4e-11, 1.4e-20); ∛m = m·r²; ∛value = ∛m·∛2^s·2^q
    pub fn cbrt(self) -> Self {
        let bits = self.to_bits();
        if bits == 0 {
            return Self::zero();
        }
        let (m, e) = normalize(bits.unsigned_abs());
        let (q, s) = (e.div_euclid(3), e.rem_euclid(3) as usize);
        let mut r = mul61(mul61(RCBRT_SEED_61[0], m) + RCBRT_SEED_61[1], m) + RCBRT_SEED_61[2];
        for _ in 0..3 {
            let t = mul61(mul61(mul61(m, r), r), r);
            // (4 - t)/3 = 1 + (1 - t)/3: 4 does not fit Q2.61
            r = mul61(r, ONE61 + mul61(ONE61 - t, THIRD_61));
        }
        let root = mul61(mul61(mul61(m, r), r), CBRT_2S_61[s]);
        let root = scale_to_q32(root, q);
        Self::from_bits(if bits < 0 { -root } else { root })
    }

    /// The angle in Q2.61 brought into [-π/4, π/4], and its quarter turns (mod 4)
    #[inline]
    fn quadrant(self) -> (i64, u8) {
        let mut angle = self.to_bits();
        // [-π, π]: |angle|·2^29 fits Q2.61
        if angle > PI_RAW || angle < -PI_RAW {
            angle %= TWO_PI_RAW;
            if angle > PI_RAW {
                angle -= TWO_PI_RAW;
            } else if angle < -PI_RAW {
                angle += TWO_PI_RAW;
            }
        }
        let a = angle << (F61 - FRAC);
        let k: i64 = if a > PI_4_61 {
            if a > PI3_4_61 { 2 } else { 1 }
        } else if a < -PI_4_61 {
            if a < -PI3_4_61 { -2 } else { -1 }
        } else {
            0
        };
        (a - k * PI_2_61, (k & 3) as u8)
    }

    /// sin r, |r| ≤ π/4 (Q2.61)
    #[inline]
    fn sin61(r: i64) -> i64 {
        let r2 = mul61(r, r);
        r + mul61(mul61(r2, horner61(&SIN_61, r2)), r)
    }

    /// cos r, |r| ≤ π/4 (Q2.61)
    #[inline]
    fn cos61(r: i64) -> i64 {
        let r2 = mul61(r, r);
        ONE61 + mul61(r2, horner61(&COS_61, r2))
    }

    pub fn sin(self) -> Self {
        let (r, k) = self.quadrant();
        Self::from_bits(q61_to_q32(match k {
            0 => Self::sin61(r),
            1 => Self::cos61(r),
            2 => -Self::sin61(r),
            _ => -Self::cos61(r),
        }))
    }

    pub fn cos(self) -> Self {
        let (r, k) = self.quadrant();
        Self::from_bits(q61_to_q32(match k {
            0 => Self::cos61(r),
            1 => -Self::sin61(r),
            2 => -Self::cos61(r),
            _ => Self::sin61(r),
        }))
    }

    pub fn sin_cos(self) -> (Self, Self) {
        let (r, k) = self.quadrant();
        let (s, c) = (Self::sin61(r), Self::cos61(r));
        let (s, c) = match k {
            0 => (s, c),
            1 => (c, -s),
            2 => (-s, -c),
            _ => (-c, s),
        };
        (Self::from_bits(q61_to_q32(s)), Self::from_bits(q61_to_q32(c)))
    }

    /// The tangent (saturated at ±π/2)
    pub fn tan(self) -> Self {
        let (sin, cos) = self.sin_cos();
        sin / cos
    }

    /// Four-quadrant arctangent of self (y) and other (x) in radians, in [-π, π]. 0 at the origin.
    ///
    /// CORDIC vectoring (division-free): the vector (|x|, |y|), its larger coordinate brought to
    /// 2^59 (the steps grow it by 1.65·√2), turned to the X axis by the steps of `ATAN_61`
    pub fn atan2(self, other: Real) -> Self {
        let (y, x) = (self.to_bits(), other.to_bits());
        if x == 0 && y == 0 {
            return Self::zero();
        }
        let (ax, ay) = (x.unsigned_abs(), y.unsigned_abs());
        let lz = ax.max(ay).leading_zeros();
        let (mut vx, mut vy) = match lz >= 4 {
            true => ((ax << (lz - 4)) as i64, (ay << (lz - 4)) as i64),
            false => ((ax >> (4 - lz)) as i64, (ay >> (4 - lz)) as i64),
        };
        let mut z: i64 = 0;
        for (i, step) in ATAN_61.iter().enumerate() {
            if vy > 0 {
                let nx = vx + (vy >> i);
                vy -= vx >> i;
                vx = nx;
                z += step;
            } else if vy < 0 {
                let nx = vx - (vy >> i);
                vy += vx >> i;
                vx = nx;
                z -= step;
            } else {
                break;
            }
        }
        // atan(|y|/|x|) in [0, π/2]
        let base = q61_to_q32(z);
        let angle = match x >= 0 {
            true => base,
            false => PI_RAW - base,
        };
        Self::from_bits(if y >= 0 { angle } else { -angle })
    }

    /// The arccosine in [0, π] (of the value clamped to [-1, 1], as a rounding can bring a cosine
    /// beyond them): atan2(√(1 - x²), x), with 1 - x² as (1 - x)(1 + x), more accurate near ±1
    pub fn acos(self) -> Self {
        let x = self.clamp(-Self::one(), Self::one());
        let s = ((Self::one() - x) * (Self::one() + x)).sqrt().unwrap_or(Self::zero());
        s.atan2(x)
    }

    /// The arcsine in [-π/2, π/2] (of the value clamped to [-1, 1]): atan2(x, √(1 - x²))
    pub fn asin(self) -> Self {
        let x = self.clamp(-Self::one(), Self::one());
        let c = ((Self::one() - x) * (Self::one() + x)).sqrt().unwrap_or(Self::zero());
        x.atan2(c)
    }

    /// The exponential: saturated above 21.48 (see `EXP_MAX_RAW`), zero below -22.87.
    ///
    /// x = k·ln 2 + r, |r| ≤ ln 2 / 2: exp x = 2^k·exp r, exp r a polynomial (`EXP_61`)
    pub fn exp(self) -> Self {
        let bits = self.to_bits();
        if bits > EXP_MAX_RAW {
            return Self::from_bits(i64::MAX);
        } else if bits < EXP_MIN_RAW {
            return Self::zero();
        }
        // k = round(x / ln 2), in [-33, 31]
        let k = (mul_shift(bits, INV_LN_2_RAW, FRAC) + (1 << (FRAC - 1))) >> FRAC;
        // r = x - k·ln 2 in Q2.61, through an i128: x·2^29 reaches 2^66
        let r = (((bits as i128) << (F61 - FRAC)) - k as i128 * LN_2_61 as i128) as i64;
        let e = ONE61 + mul61(r, horner61(&EXP_61, r));
        Self::from_bits(scale_to_q32(e, k as i32))
    }

    /// Natural logarithm (zero for a value not above zero: there is no -∞ nor NaN).
    ///
    /// x = m·2^e, m in [√½, √2): ln x = e·ln 2 + ln m, ln m = 2·atanh z, z = (m - 1)/(m + 1) in
    /// [-0.1716, 0.1716], a polynomial (`LN_61`)
    pub fn ln(self) -> Self {
        let bits = self.to_bits();
        if bits <= 0 {
            return Self::zero();
        }
        let (mut m, mut e) = normalize(bits as u64);
        if m > SQRT_2_61 {
            m >>= 1;
            e += 1;
        }
        let z = div_shift(m - ONE61, m + ONE61, F61);
        let ln_m = mul61(z, horner61(&LN_61, mul61(z, z)));
        // In an i128: e·ln 2 reaches 21.5 (Q2.61 holds ±4)
        let total = ln_m as i128 + e as i128 * LN_2_61 as i128;
        let magnitude = ((total.unsigned_abs() + (1 << (F61 - FRAC - 1))) >> (F61 - FRAC)) as u64;
        Self::from_bits(signed(magnitude, total < 0))
    }

    /// Sign function.
    ///
    /// Preserves the original implementation's behavior:
    /// sign(0) = 1.
    pub fn sign(self) -> Self {
        match self.to_bits() < 0 {
            true => -Self::one(),
            false => Self::one(),
        }
    }

    /// The smaller one; `r1` if one is missing (as the other backends: `vmin(None, Some(x))` is
    /// `None`)
    pub fn vmin(r1: Option<Real>, r2: Option<Real>) -> Option<Self> {
        match (r1, r2) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, _) => a,
        }
    }

    /// The larger one; `r1` if one is missing (as the other backends: `vmax(None, Some(x))` is
    /// `None`)
    pub fn vmax(r1: Option<Real>, r2: Option<Real>) -> Option<Self> {
        match (r1, r2) {
            (Some(a), Some(b)) => Some(a.max(b)),
            (a, _) => a,
        }
    }
}

// -------------------------------------------------------------------------------------------------
// Arithmetic: saturating, the products and quotients rounded to the nearest
// -------------------------------------------------------------------------------------------------

impl Add for Real {
    type Output = Self;

    #[inline]
    fn add(self, rhs: Self) -> Self {
        Self::from_bits(self.to_bits().saturating_add(rhs.to_bits()))
    }
}

impl AddAssign for Real {
    #[inline]
    fn add_assign(&mut self, rhs: Self) {
        *self = *self + rhs;
    }
}

impl Sub for Real {
    type Output = Self;

    #[inline]
    fn sub(self, rhs: Self) -> Self {
        Self::from_bits(self.to_bits().saturating_sub(rhs.to_bits()))
    }
}

impl SubAssign for Real {
    #[inline]
    fn sub_assign(&mut self, rhs: Self) {
        *self = *self - rhs;
    }
}

impl Mul for Real {
    type Output = Self;

    #[inline]
    fn mul(self, rhs: Self) -> Self {
        Self::from_bits(mul_shift(self.to_bits(), rhs.to_bits(), FRAC))
    }
}

impl MulAssign for Real {
    #[inline]
    fn mul_assign(&mut self, rhs: Self) {
        *self = *self * rhs;
    }
}

impl Div for Real {
    type Output = Self;

    #[inline]
    fn div(self, rhs: Self) -> Self {
        Self::from_bits(div_shift(self.to_bits(), rhs.to_bits(), FRAC))
    }
}

impl DivAssign for Real {
    #[inline]
    fn div_assign(&mut self, rhs: Self) {
        *self = *self / rhs;
    }
}

impl Neg for Real {
    type Output = Self;

    #[inline]
    fn neg(self) -> Self {
        Self::from_bits(self.to_bits().saturating_neg())
    }
}

// -------------------------------------------------------------------------------------------------
// Comparisons
// -------------------------------------------------------------------------------------------------

impl PartialEq for Real {
    #[inline]
    fn eq(&self, rhs: &Self) -> bool {
        self.to_bits() == rhs.to_bits()
    }
}

impl Eq for Real {}

impl PartialOrd for Real {
    #[inline]
    fn partial_cmp(&self, rhs: &Self) -> Option<Ordering> {
        Some(self.cmp(rhs))
    }
}

impl Ord for Real {
    #[inline]
    fn cmp(&self, rhs: &Self) -> Ordering {
        self.to_bits().cmp(&rhs.to_bits())
    }

    #[inline]
    fn max(self, other: Self) -> Self {
        Self::from_bits(self.to_bits().max(other.to_bits()))
    }

    #[inline]
    fn min(self, other: Self) -> Self {
        Self::from_bits(self.to_bits().min(other.to_bits()))
    }

    /// Never panics (`Ord::clamp` does when min > max): min wins
    #[inline]
    fn clamp(self, min: Self, max: Self) -> Self {
        Self::from_bits(self.to_bits().min(max.to_bits()).max(min.to_bits()))
    }
}

// -------------------------------------------------------------------------------------------------
// Formatting
// -------------------------------------------------------------------------------------------------

/// The exact decimal value is long (32 fractional bits): as the 128-bit fixed point backend, it is
/// printed rounded to 4 decimals, as the floats, with one at least (`3.0`, `-0.125`). Integer
/// formatting only
impl fmt::Debug for Real {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // In ten-thousandths, rounded half away from zero (below 2^31·10^4: fits)
        let steps = mul_shift(self.to_bits(), 10_000, FRAC);
        let magnitude = steps.unsigned_abs();
        let (int, mut frac, mut digits) = (magnitude / 10_000, magnitude % 10_000, 4);
        while digits > 1 && frac % 10 == 0 {
            frac /= 10;
            digits -= 1;
        }
        let sign = if steps < 0 { "-" } else { "" };
        write!(f, "{sign}{int}.{frac:0digits$}")
    }
}

#[cfg(feature = "with-defmt")]
impl defmt::Format for Real {
    fn format(&self, fmt: defmt::Formatter) {
        defmt::write!(fmt, "{:?}", self.rdp(4).to_f64());
    }
}

#[cfg(all(test, feature = "std"))]
mod tests;
