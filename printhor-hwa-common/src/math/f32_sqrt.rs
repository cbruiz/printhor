//! The square root of an `f32`, the same whatever the backend of [super::Real]: the f32 backend
//! and the `f32` quantities of every backend ([super::RealOps] for `f32`). `f32::sqrt` is not in
//! `core`. Only the target picks how (no feature):
//! - ARM with FPU (hard-float ABI: Cortex-M4F): the IEEE instruction, correctly rounded.
//! - ARM without FPU (soft-float ABI: Cortex-M0+): each float operation is a library call (~4 µs
//!   on a 64 MHz M0+, ~85 µs for an approximation of ~20 of them). The integer bit-by-bit root
//!   costs ~5 µs there and is correctly rounded.
//! - Elsewhere (the host): the inverse square root, three Newton iterations and a division-free
//!   correction, within 1 ulp.

/// The square root of `x`: `None` when negative. `-0.0` gives `0.0`
#[inline]
pub fn sqrt_f32(x: f32) -> Option<f32> {
    if x < 0.0 {
        None
    } else if x == 0.0 {
        // Also -0.0, which compares equal to zero but has the sign bit set
        Some(0.0)
    } else {
        Some(root(x))
    }
}

/// The square root of a positive `x` (or NaN, or infinity)
#[cfg(all(target_arch = "arm", target_abi = "eabihf"))]
#[inline(always)]
fn root(x: f32) -> f32 {
    let root: f32;
    // SAFETY: a register-only floating point instruction
    unsafe {
        core::arch::asm!(
            "vsqrt.f32 {0}, {1}",
            out(sreg) root,
            in(sreg) x,
            options(pure, nomem, nostack)
        );
    }
    root
}

/// The square root of a positive `x` (or NaN, or infinity)
#[cfg(all(target_arch = "arm", not(target_abi = "eabihf")))]
#[inline(always)]
fn root(x: f32) -> f32 {
    sqrt_bitwise(x)
}

/// The square root of a positive `x` (or NaN, or infinity): `r = x·y` from `y ≈ 1/√x` (no
/// division), and the Markstein/Heron correction `r += ½·y·(x − r²)` (the uncorrected estimate
/// drifts a few ulps)
#[cfg(not(target_arch = "arm"))]
#[inline]
fn root(x: f32) -> f32 {
    if !x.is_finite() {
        return x;
    }
    // Subnormals defeat the exponent-based seed: scaled by an even power of two (exact), undone
    // on the result (√(x·4^k) = √x·2^k)
    let (x, unscale) = match x < f32::MIN_POSITIVE {
        true => (x * 16_777_216.0, 1.0 / 4096.0),
        false => (x, 1.0),
    };
    let y = inverse_sqrt(x);
    let r = x * y;
    (r + 0.5 * y * (x - r * r)) * unscale
}

/// `1/√x` for a positive normal `x`: the bit-level seed of 'ID Software' and three Newton
/// iterations
#[cfg(not(target_arch = "arm"))]
#[inline(always)]
fn inverse_sqrt(x: f32) -> f32 {
    let half = x * 0.5;
    let mut y = f32::from_bits(0x5F37_5A86_i32.wrapping_sub(x.to_bits() as i32 >> 1) as u32);
    y = y * (1.5 - half * y * y);
    y = y * (1.5 - half * y * y);
    y = y * (1.5 - half * y * y);
    y
}

/// The correctly rounded square root of a positive `x` with integer operations only (fdlibm
/// `e_sqrtf.c`, round to nearest): the root without FPU. `x` itself when not positive or not
/// finite
pub fn sqrt_bitwise(x: f32) -> f32 {
    if x <= 0.0 || !x.is_finite() {
        return x;
    }
    let mut ix = x.to_bits() as i32;
    let mut m = ix >> 23;
    if m == 0 {
        // Subnormal: normalize
        let mut i = 0;
        while (ix & 0x0080_0000) == 0 {
            ix <<= 1;
            i += 1;
        }
        m -= i - 1;
    }
    m -= 127;
    ix = (ix & 0x007f_ffff) | 0x0080_0000;
    if (m & 1) != 0 {
        ix += ix;
    }
    m >>= 1;
    ix += ix;
    let mut q: i32 = 0;
    let mut s: i32 = 0;
    let mut r: i32 = 0x0100_0000;
    while r != 0 {
        let t = s + r;
        if t <= ix {
            s = t + r;
            ix -= t;
            q += r;
        }
        ix += ix;
        r >>= 1;
    }
    if ix != 0 {
        q += q & 1;
    }
    let bits = (q >> 1) + 0x3f00_0000 + (m << 23);
    f32::from_bits(bits as u32)
}
