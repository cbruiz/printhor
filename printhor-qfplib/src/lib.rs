//! [Qfplib-M0-full](https://www.quinapalus.com/qfplib-m0-full.html) (release 20240105, by Mark
//! Owen): IEEE 754 single and double precision arithmetic for the Cortex-M0 and M0+ (ARMv6-M), in
//! assembly, with zero-cost Rust bindings.
//!
//! On an MCU without FPU every float operation is a call to a software routine. Those of the
//! compiler (compiler-builtins) are portable Rust; Qfplib's are hand-written for the Thumb-1
//! instruction set, several times faster (the division and the square root, ~6×; the double
//! precision functions, faster than the compiler's single precision ones) and smaller.
//!
//! # Licence
//!
//! Qfplib is licensed under version 2 of the GNU GPL only, and so is this crate (`LICENCE`): a
//! program that links it is a work based on it, which the GPL v2 covers as a whole.
//!
//! # Targets
//!
//! The library runs on the targets of the ARMv6-M (`thumbv6m-none-eabi`: Cortex-M0, M0+) and the
//! ARMv8-M Baseline (`thumbv8m.base-none-eabi`: Cortex-M23). On the other Arm targets the crate
//! does not build (with an FPU, or on a Cortex-M3/M4/M7, the compiler's operations are the ones to
//! use); elsewhere (the host) it is empty.
//!
//! # The bindings
//!
//! One function per routine, with the routine's name and C prototype (`asm/qfplib-m0-full.h`).
//! Each one is `#[inline(always)]`: a `bl` to the routine with the arguments in `r0`–`r3`, as the
//! AAPCS passes them (the same code as a call to the compiler's routines). The call is declared
//! *pure* to the compiler: the routines only read their arguments and write their results (no
//! memory, no static storage), so the compiler drops a call whose result is not used, merges
//! repeated ones and moves them out of loops, as it does with its own float operations. What it
//! can not do is evaluate them at compile time: a `const` evaluates with the compiler's arithmetic.
//!
//! # Deviations from IEEE 754
//!
//! Those of the library:
//! - NaNs are converted to infinities, on input and on output: no routine returns a NaN.
//! - Denormals are flushed to zero, on input and on output.
//! - The single precision trigonometric functions need an argument within ±128, the double
//!   precision ones within ±1024.
//!
//! Otherwise the addition, subtraction, multiplication, division and square root are correctly
//! rounded (to nearest, ties to even): the same results as the compiler's. The other functions
//! are accurate to about 1 ulp (less near the zeros of a function, such as the logarithm near one
//! or the sine near multiples of π). The comparisons return 0 when equal (−0 equals +0), 1 when
//! the first argument is greater and −1 when it is less.
#![no_std]

#[cfg(all(target_arch = "arm", not(qfplib_asm)))]
compile_error!(
    "printhor-qfplib: Qfplib-M0 runs on the ARMv6-M (thumbv6m: Cortex-M0, M0+) and the ARMv8-M \
    Baseline (thumbv8m.base: Cortex-M23). With an FPU, or on a Cortex-M3/M4/M7, use the compiler's \
    float operations (printhor: `float-point-f32-impl`)"
);

#[cfg(qfplib_asm)]
pub use bindings::*;

#[cfg(qfplib_asm)]
mod bindings {
    // The library, in its own section: the linker keeps it whole or drops it whole (its routines
    // fall through into each other), and a linker script can place it (in RAM, for instance). The
    // source is `asm/qfplib-m0-full.s` in LLVM's syntax: see the build script
    core::arch::global_asm!(
        ".pushsection .text.qfplib,\"ax\",%progbits",
        include_str!(concat!(env!("OUT_DIR"), "/qfplib-m0-full.s")),
        ".popsection",
        options(raw)
    );

    /// The routines, as `asm/qfplib-m0-full.h` declares them. Only their symbols are used (the
    /// operand of the `bl` of each binding)
    #[allow(dead_code)]
    mod routines {
        unsafe extern "aapcs" {
            pub fn qfp_fadd(x: f32, y: f32) -> f32;
            pub fn qfp_fsub(x: f32, y: f32) -> f32;
            pub fn qfp_fmul(x: f32, y: f32) -> f32;
            pub fn qfp_fdiv(x: f32, y: f32) -> f32;
            pub fn qfp_fcmp(x: f32, y: f32) -> i32;
            pub fn qfp_fsqrt(x: f32) -> f32;
            pub fn qfp_float2int(x: f32) -> i32;
            pub fn qfp_float2fix(x: f32, f: i32) -> i32;
            pub fn qfp_float2uint(x: f32) -> u32;
            pub fn qfp_float2ufix(x: f32, f: i32) -> u32;
            pub fn qfp_int2float(x: i32) -> f32;
            pub fn qfp_fix2float(x: i32, f: i32) -> f32;
            pub fn qfp_uint2float(x: u32) -> f32;
            pub fn qfp_ufix2float(x: u32, f: i32) -> f32;
            pub fn qfp_int642float(x: i64) -> f32;
            pub fn qfp_fix642float(x: i64, f: i32) -> f32;
            pub fn qfp_uint642float(x: u64) -> f32;
            pub fn qfp_ufix642float(x: u64, f: i32) -> f32;
            pub fn qfp_fcos(x: f32) -> f32;
            pub fn qfp_fsin(x: f32) -> f32;
            pub fn qfp_ftan(x: f32) -> f32;
            pub fn qfp_fatan2(y: f32, x: f32) -> f32;
            pub fn qfp_fexp(x: f32) -> f32;
            pub fn qfp_fln(x: f32) -> f32;

            pub fn qfp_dadd(x: f64, y: f64) -> f64;
            pub fn qfp_dsub(x: f64, y: f64) -> f64;
            pub fn qfp_dmul(x: f64, y: f64) -> f64;
            pub fn qfp_ddiv(x: f64, y: f64) -> f64;
            pub fn qfp_dsqrt(x: f64) -> f64;
            pub fn qfp_dcos(x: f64) -> f64;
            pub fn qfp_dsin(x: f64) -> f64;
            pub fn qfp_dtan(x: f64) -> f64;
            pub fn qfp_datan2(y: f64, x: f64) -> f64;
            pub fn qfp_dexp(x: f64) -> f64;
            pub fn qfp_dln(x: f64) -> f64;
            pub fn qfp_dcmp(x: f64, y: f64) -> i32;

            pub fn qfp_float2int64(x: f32) -> i64;
            pub fn qfp_float2fix64(x: f32, f: i32) -> i64;
            pub fn qfp_float2uint64(x: f32) -> u64;
            pub fn qfp_float2ufix64(x: f32, f: i32) -> u64;
            pub fn qfp_float2int_z(x: f32) -> i32;
            pub fn qfp_float2int64_z(x: f32) -> i64;

            pub fn qfp_double2int(x: f64) -> i32;
            pub fn qfp_double2fix(x: f64, f: i32) -> i32;
            pub fn qfp_double2uint(x: f64) -> u32;
            pub fn qfp_double2ufix(x: f64, f: i32) -> u32;
            pub fn qfp_double2int64(x: f64) -> i64;
            pub fn qfp_double2fix64(x: f64, f: i32) -> i64;
            pub fn qfp_double2uint64(x: f64) -> u64;
            pub fn qfp_double2ufix64(x: f64, f: i32) -> u64;
            pub fn qfp_double2int_z(x: f64) -> i32;
            pub fn qfp_double2int64_z(x: f64) -> i64;

            pub fn qfp_int2double(x: i32) -> f64;
            pub fn qfp_fix2double(x: i32, f: i32) -> f64;
            pub fn qfp_uint2double(x: u32) -> f64;
            pub fn qfp_ufix2double(x: u32, f: i32) -> f64;
            pub fn qfp_int642double(x: i64) -> f64;
            pub fn qfp_fix642double(x: i64, f: i32) -> f64;
            pub fn qfp_uint642double(x: u64) -> f64;
            pub fn qfp_ufix642double(x: u64, f: i32) -> f64;

            pub fn qfp_double2float(x: f64) -> f32;
            pub fn qfp_float2double(x: f32) -> f64;
        }
    }

    /// `bl` to a routine: the argument words in `r0`, `r1`, ... (AAPCS: a 64-bit value in an
    /// even/odd pair, its low word first), the result in `r0` (`=> 1`) or `r0:r1` (`=> 2`, a
    /// 64-bit value). The routines follow the AAPCS: they keep `r4`–`r11` and `sp`, and may
    /// change `r0`–`r3`, `r12`, `lr` and the flags (`clobber_abi`). Pure, without memory access:
    /// they read nothing but their arguments and have no static storage (the stack they use is
    /// their own, below `sp`: no `nostack`, so it is aligned as for any call)
    macro_rules! bl {
        ($f:ident($a0:expr) => 1) => {{
            let mut r0: u32 = $a0;
            // SAFETY: see the macro's documentation
            unsafe {
                core::arch::asm!(
                    "bl {f}", f = sym routines::$f,
                    inout("r0") r0,
                    clobber_abi("C"), options(pure, nomem)
                )
            };
            r0
        }};
        ($f:ident($a0:expr, $a1:expr) => 1) => {{
            let mut r0: u32 = $a0;
            // SAFETY: see the macro's documentation
            unsafe {
                core::arch::asm!(
                    "bl {f}", f = sym routines::$f,
                    inout("r0") r0, in("r1") $a1,
                    clobber_abi("C"), options(pure, nomem)
                )
            };
            r0
        }};
        ($f:ident($a0:expr, $a1:expr, $a2:expr) => 1) => {{
            let mut r0: u32 = $a0;
            // SAFETY: see the macro's documentation
            unsafe {
                core::arch::asm!(
                    "bl {f}", f = sym routines::$f,
                    inout("r0") r0, in("r1") $a1, in("r2") $a2,
                    clobber_abi("C"), options(pure, nomem)
                )
            };
            r0
        }};
        ($f:ident($a0:expr, $a1:expr, $a2:expr, $a3:expr) => 1) => {{
            let mut r0: u32 = $a0;
            // SAFETY: see the macro's documentation
            unsafe {
                core::arch::asm!(
                    "bl {f}", f = sym routines::$f,
                    inout("r0") r0, in("r1") $a1, in("r2") $a2, in("r3") $a3,
                    clobber_abi("C"), options(pure, nomem)
                )
            };
            r0
        }};
        ($f:ident($a0:expr) => 2) => {{
            let mut r0: u32 = $a0;
            let r1: u32;
            // SAFETY: see the macro's documentation
            unsafe {
                core::arch::asm!(
                    "bl {f}", f = sym routines::$f,
                    inout("r0") r0, lateout("r1") r1,
                    clobber_abi("C"), options(pure, nomem)
                )
            };
            join(r0, r1)
        }};
        ($f:ident($a0:expr, $a1:expr) => 2) => {{
            let (mut r0, mut r1): (u32, u32) = ($a0, $a1);
            // SAFETY: see the macro's documentation
            unsafe {
                core::arch::asm!(
                    "bl {f}", f = sym routines::$f,
                    inout("r0") r0, inout("r1") r1,
                    clobber_abi("C"), options(pure, nomem)
                )
            };
            join(r0, r1)
        }};
        ($f:ident($a0:expr, $a1:expr, $a2:expr) => 2) => {{
            let (mut r0, mut r1): (u32, u32) = ($a0, $a1);
            // SAFETY: see the macro's documentation
            unsafe {
                core::arch::asm!(
                    "bl {f}", f = sym routines::$f,
                    inout("r0") r0, inout("r1") r1, in("r2") $a2,
                    clobber_abi("C"), options(pure, nomem)
                )
            };
            join(r0, r1)
        }};
        ($f:ident($a0:expr, $a1:expr, $a2:expr, $a3:expr) => 2) => {{
            let (mut r0, mut r1): (u32, u32) = ($a0, $a1);
            // SAFETY: see the macro's documentation
            unsafe {
                core::arch::asm!(
                    "bl {f}", f = sym routines::$f,
                    inout("r0") r0, inout("r1") r1, in("r2") $a2, in("r3") $a3,
                    clobber_abi("C"), options(pure, nomem)
                )
            };
            join(r0, r1)
        }};
    }

    /// The words of a 64-bit value, the low one first (AAPCS)
    #[inline(always)]
    const fn split(v: u64) -> (u32, u32) {
        (v as u32, (v >> 32) as u32)
    }

    /// A 64-bit value from its words, the low one first (AAPCS)
    #[inline(always)]
    const fn join(lo: u32, hi: u32) -> u64 {
        lo as u64 | (hi as u64) << 32
    }

    /// `(f32, f32) -> f32`, `(f32) -> f32`, `(f64, f64) -> f64`, `(f64) -> f64`, `(f32, f32) ->
    /// i32` and `(f64, f64) -> i32`: the arithmetic, the functions and the comparisons
    macro_rules! float_fns {
        ($($(#[$doc:meta])* $name:ident: ($($a:ident),+) -> $kind:ident;)*) => {
            $(float_fns!(@one $(#[$doc])* $name ($($a),+) $kind);)*
        };
        (@one $(#[$doc:meta])* $name:ident ($x:ident, $y:ident) f32) => {
            $(#[$doc])*
            #[inline(always)]
            pub fn $name($x: f32, $y: f32) -> f32 {
                f32::from_bits(bl!($name($x.to_bits(), $y.to_bits()) => 1))
            }
        };
        (@one $(#[$doc:meta])* $name:ident ($x:ident) f32) => {
            $(#[$doc])*
            #[inline(always)]
            pub fn $name($x: f32) -> f32 {
                f32::from_bits(bl!($name($x.to_bits()) => 1))
            }
        };
        (@one $(#[$doc:meta])* $name:ident ($x:ident, $y:ident) f64) => {
            $(#[$doc])*
            #[inline(always)]
            pub fn $name($x: f64, $y: f64) -> f64 {
                let ((x0, x1), (y0, y1)) = (split($x.to_bits()), split($y.to_bits()));
                f64::from_bits(bl!($name(x0, x1, y0, y1) => 2))
            }
        };
        (@one $(#[$doc:meta])* $name:ident ($x:ident) f64) => {
            $(#[$doc])*
            #[inline(always)]
            pub fn $name($x: f64) -> f64 {
                let (x0, x1) = split($x.to_bits());
                f64::from_bits(bl!($name(x0, x1) => 2))
            }
        };
        (@one $(#[$doc:meta])* $name:ident ($x:ident, $y:ident) cmp32) => {
            $(#[$doc])*
            #[inline(always)]
            pub fn $name($x: f32, $y: f32) -> i32 {
                bl!($name($x.to_bits(), $y.to_bits()) => 1) as i32
            }
        };
        (@one $(#[$doc:meta])* $name:ident ($x:ident, $y:ident) cmp64) => {
            $(#[$doc])*
            #[inline(always)]
            pub fn $name($x: f64, $y: f64) -> i32 {
                let ((x0, x1), (y0, y1)) = (split($x.to_bits()), split($y.to_bits()));
                bl!($name(x0, x1, y0, y1) => 1) as i32
            }
        };
    }

    float_fns! {
        /// `x + y`, correctly rounded
        qfp_fadd: (x, y) -> f32;
        /// `x − y`, correctly rounded
        qfp_fsub: (x, y) -> f32;
        /// `x · y`, correctly rounded
        qfp_fmul: (x, y) -> f32;
        /// `x / y`, correctly rounded
        qfp_fdiv: (x, y) -> f32;
        /// The square root of `x`, correctly rounded
        qfp_fsqrt: (x) -> f32;
        /// The cosine of `x` (radians, within ±128)
        qfp_fcos: (x) -> f32;
        /// The sine of `x` (radians, within ±128)
        qfp_fsin: (x) -> f32;
        /// The tangent of `x` (radians, within ±128)
        qfp_ftan: (x) -> f32;
        /// The four-quadrant arctangent of `y/x`, in radians
        qfp_fatan2: (y, x) -> f32;
        /// `eˣ`
        qfp_fexp: (x) -> f32;
        /// The natural logarithm of `x`
        qfp_fln: (x) -> f32;
        /// The order of `x` and `y`: 0 when equal (−0 equals +0), 1 when `x > y`, −1 when `x < y`
        qfp_fcmp: (x, y) -> cmp32;

        /// `x + y`, correctly rounded
        qfp_dadd: (x, y) -> f64;
        /// `x − y`, correctly rounded
        qfp_dsub: (x, y) -> f64;
        /// `x · y`, correctly rounded
        qfp_dmul: (x, y) -> f64;
        /// `x / y`, correctly rounded
        qfp_ddiv: (x, y) -> f64;
        /// The square root of `x`, correctly rounded
        qfp_dsqrt: (x) -> f64;
        /// The cosine of `x` (radians, within ±1024)
        qfp_dcos: (x) -> f64;
        /// The sine of `x` (radians, within ±1024)
        qfp_dsin: (x) -> f64;
        /// The tangent of `x` (radians, within ±1024)
        qfp_dtan: (x) -> f64;
        /// The four-quadrant arctangent of `y/x`, in radians
        qfp_datan2: (y, x) -> f64;
        /// `eˣ`
        qfp_dexp: (x) -> f64;
        /// The natural logarithm of `x`
        qfp_dln: (x) -> f64;
        /// The order of `x` and `y`: 0 when equal (−0 equals +0), 1 when `x > y`, −1 when `x < y`
        qfp_dcmp: (x, y) -> cmp64;
    }

    // The conversions. "fix": a fixed point number with `f` fractional bits. From a float, rounded
    // towards −∞ (towards zero: the `_z` ones) and clamped to the range of the integer type; to a
    // float, rounded to nearest

    /// `x` to an `i32`, rounded towards −∞, clamped
    #[inline(always)]
    pub fn qfp_float2int(x: f32) -> i32 {
        bl!(qfp_float2int(x.to_bits()) => 1) as i32
    }

    /// `x·2^f` to an `i32`, rounded towards −∞, clamped
    #[inline(always)]
    pub fn qfp_float2fix(x: f32, f: i32) -> i32 {
        bl!(qfp_float2fix(x.to_bits(), f as u32) => 1) as i32
    }

    /// `x` to a `u32`, rounded towards −∞, clamped (negative: 0)
    #[inline(always)]
    pub fn qfp_float2uint(x: f32) -> u32 {
        bl!(qfp_float2uint(x.to_bits()) => 1)
    }

    /// `x·2^f` to a `u32`, rounded towards −∞, clamped (negative: 0)
    #[inline(always)]
    pub fn qfp_float2ufix(x: f32, f: i32) -> u32 {
        bl!(qfp_float2ufix(x.to_bits(), f as u32) => 1)
    }

    /// `x` to an `i32`, rounded towards zero (as `as`), clamped
    #[inline(always)]
    pub fn qfp_float2int_z(x: f32) -> i32 {
        bl!(qfp_float2int_z(x.to_bits()) => 1) as i32
    }

    /// `x` to an `i64`, rounded towards −∞, clamped
    #[inline(always)]
    pub fn qfp_float2int64(x: f32) -> i64 {
        bl!(qfp_float2int64(x.to_bits()) => 2) as i64
    }

    /// `x·2^f` to an `i64`, rounded towards −∞, clamped
    #[inline(always)]
    pub fn qfp_float2fix64(x: f32, f: i32) -> i64 {
        bl!(qfp_float2fix64(x.to_bits(), f as u32) => 2) as i64
    }

    /// `x` to a `u64`, rounded towards −∞, clamped (negative: 0)
    #[inline(always)]
    pub fn qfp_float2uint64(x: f32) -> u64 {
        bl!(qfp_float2uint64(x.to_bits()) => 2)
    }

    /// `x·2^f` to a `u64`, rounded towards −∞, clamped (negative: 0)
    #[inline(always)]
    pub fn qfp_float2ufix64(x: f32, f: i32) -> u64 {
        bl!(qfp_float2ufix64(x.to_bits(), f as u32) => 2)
    }

    /// `x` to an `i64`, rounded towards zero (as `as`), clamped
    #[inline(always)]
    pub fn qfp_float2int64_z(x: f32) -> i64 {
        bl!(qfp_float2int64_z(x.to_bits()) => 2) as i64
    }

    /// `x` to an `f32`, rounded
    #[inline(always)]
    pub fn qfp_int2float(x: i32) -> f32 {
        f32::from_bits(bl!(qfp_int2float(x as u32) => 1))
    }

    /// `x·2^−f` to an `f32`, rounded
    #[inline(always)]
    pub fn qfp_fix2float(x: i32, f: i32) -> f32 {
        f32::from_bits(bl!(qfp_fix2float(x as u32, f as u32) => 1))
    }

    /// `x` to an `f32`, rounded
    #[inline(always)]
    pub fn qfp_uint2float(x: u32) -> f32 {
        f32::from_bits(bl!(qfp_uint2float(x) => 1))
    }

    /// `x·2^−f` to an `f32`, rounded
    #[inline(always)]
    pub fn qfp_ufix2float(x: u32, f: i32) -> f32 {
        f32::from_bits(bl!(qfp_ufix2float(x, f as u32) => 1))
    }

    /// `x` to an `f32`, rounded
    #[inline(always)]
    pub fn qfp_int642float(x: i64) -> f32 {
        let (x0, x1) = split(x as u64);
        f32::from_bits(bl!(qfp_int642float(x0, x1) => 1))
    }

    /// `x·2^−f` to an `f32`, rounded
    #[inline(always)]
    pub fn qfp_fix642float(x: i64, f: i32) -> f32 {
        let (x0, x1) = split(x as u64);
        f32::from_bits(bl!(qfp_fix642float(x0, x1, f as u32) => 1))
    }

    /// `x` to an `f32`, rounded
    #[inline(always)]
    pub fn qfp_uint642float(x: u64) -> f32 {
        let (x0, x1) = split(x);
        f32::from_bits(bl!(qfp_uint642float(x0, x1) => 1))
    }

    /// `x·2^−f` to an `f32`, rounded
    #[inline(always)]
    pub fn qfp_ufix642float(x: u64, f: i32) -> f32 {
        let (x0, x1) = split(x);
        f32::from_bits(bl!(qfp_ufix642float(x0, x1, f as u32) => 1))
    }

    /// `x` to an `i32`, rounded towards −∞, clamped
    #[inline(always)]
    pub fn qfp_double2int(x: f64) -> i32 {
        let (x0, x1) = split(x.to_bits());
        bl!(qfp_double2int(x0, x1) => 1) as i32
    }

    /// `x·2^f` to an `i32`, rounded towards −∞, clamped
    #[inline(always)]
    pub fn qfp_double2fix(x: f64, f: i32) -> i32 {
        let (x0, x1) = split(x.to_bits());
        bl!(qfp_double2fix(x0, x1, f as u32) => 1) as i32
    }

    /// `x` to a `u32`, rounded towards −∞, clamped (negative: 0)
    #[inline(always)]
    pub fn qfp_double2uint(x: f64) -> u32 {
        let (x0, x1) = split(x.to_bits());
        bl!(qfp_double2uint(x0, x1) => 1)
    }

    /// `x·2^f` to a `u32`, rounded towards −∞, clamped (negative: 0)
    #[inline(always)]
    pub fn qfp_double2ufix(x: f64, f: i32) -> u32 {
        let (x0, x1) = split(x.to_bits());
        bl!(qfp_double2ufix(x0, x1, f as u32) => 1)
    }

    /// `x` to an `i32`, rounded towards zero (as `as`), clamped
    #[inline(always)]
    pub fn qfp_double2int_z(x: f64) -> i32 {
        let (x0, x1) = split(x.to_bits());
        bl!(qfp_double2int_z(x0, x1) => 1) as i32
    }

    /// `x` to an `i64`, rounded towards −∞, clamped
    #[inline(always)]
    pub fn qfp_double2int64(x: f64) -> i64 {
        let (x0, x1) = split(x.to_bits());
        bl!(qfp_double2int64(x0, x1) => 2) as i64
    }

    /// `x·2^f` to an `i64`, rounded towards −∞, clamped
    #[inline(always)]
    pub fn qfp_double2fix64(x: f64, f: i32) -> i64 {
        let (x0, x1) = split(x.to_bits());
        bl!(qfp_double2fix64(x0, x1, f as u32) => 2) as i64
    }

    /// `x` to a `u64`, rounded towards −∞, clamped (negative: 0)
    #[inline(always)]
    pub fn qfp_double2uint64(x: f64) -> u64 {
        let (x0, x1) = split(x.to_bits());
        bl!(qfp_double2uint64(x0, x1) => 2)
    }

    /// `x·2^f` to a `u64`, rounded towards −∞, clamped (negative: 0)
    #[inline(always)]
    pub fn qfp_double2ufix64(x: f64, f: i32) -> u64 {
        let (x0, x1) = split(x.to_bits());
        bl!(qfp_double2ufix64(x0, x1, f as u32) => 2)
    }

    /// `x` to an `i64`, rounded towards zero (as `as`), clamped
    #[inline(always)]
    pub fn qfp_double2int64_z(x: f64) -> i64 {
        let (x0, x1) = split(x.to_bits());
        bl!(qfp_double2int64_z(x0, x1) => 2) as i64
    }

    /// `x` to an `f64` (exact)
    #[inline(always)]
    pub fn qfp_int2double(x: i32) -> f64 {
        f64::from_bits(bl!(qfp_int2double(x as u32) => 2))
    }

    /// `x·2^−f` to an `f64` (exact)
    #[inline(always)]
    pub fn qfp_fix2double(x: i32, f: i32) -> f64 {
        f64::from_bits(bl!(qfp_fix2double(x as u32, f as u32) => 2))
    }

    /// `x` to an `f64` (exact)
    #[inline(always)]
    pub fn qfp_uint2double(x: u32) -> f64 {
        f64::from_bits(bl!(qfp_uint2double(x) => 2))
    }

    /// `x·2^−f` to an `f64` (exact)
    #[inline(always)]
    pub fn qfp_ufix2double(x: u32, f: i32) -> f64 {
        f64::from_bits(bl!(qfp_ufix2double(x, f as u32) => 2))
    }

    /// `x` to an `f64`, rounded
    #[inline(always)]
    pub fn qfp_int642double(x: i64) -> f64 {
        let (x0, x1) = split(x as u64);
        f64::from_bits(bl!(qfp_int642double(x0, x1) => 2))
    }

    /// `x·2^−f` to an `f64`, rounded
    #[inline(always)]
    pub fn qfp_fix642double(x: i64, f: i32) -> f64 {
        let (x0, x1) = split(x as u64);
        f64::from_bits(bl!(qfp_fix642double(x0, x1, f as u32) => 2))
    }

    /// `x` to an `f64`, rounded
    #[inline(always)]
    pub fn qfp_uint642double(x: u64) -> f64 {
        let (x0, x1) = split(x);
        f64::from_bits(bl!(qfp_uint642double(x0, x1) => 2))
    }

    /// `x·2^−f` to an `f64`, rounded
    #[inline(always)]
    pub fn qfp_ufix642double(x: u64, f: i32) -> f64 {
        let (x0, x1) = split(x);
        f64::from_bits(bl!(qfp_ufix642double(x0, x1, f as u32) => 2))
    }

    /// `x` to an `f32`, rounded
    #[inline(always)]
    pub fn qfp_double2float(x: f64) -> f32 {
        let (x0, x1) = split(x.to_bits());
        f32::from_bits(bl!(qfp_double2float(x0, x1) => 1))
    }

    /// `x` to an `f64` (exact)
    #[inline(always)]
    pub fn qfp_float2double(x: f32) -> f64 {
        f64::from_bits(bl!(qfp_float2double(x.to_bits()) => 2))
    }
}
