//! The check of printhor-qfplib on an emulated Cortex-M0: Qfplib's routines, through the bindings
//! and through the `float-point-f32-qfplib-impl` backend of printhor-hwa-common (`Real`), against
//! the compiler's soft-float (compiler-builtins: correctly rounded IEEE 754) and libm.
//!
//! - The four operations, the square root and the conversions: bit for bit (but for Qfplib's
//!   documented deviations: the denormals and the NaNs are left out).
//! - The comparisons: the same order.
//! - The transcendental functions: their error against libm in double precision, within bounds.
//! - `Real`: the backend's results against those of the f32 backend's expressions, evaluated here
//!   with the compiler's operations.
//!
//! The results go out through the semihosting, and so does the exit status: 0 when every check
//! passed.
#![no_std]
#![no_main]

use core::fmt::Write;
use cortex_m_rt::entry;
use printhor_hwa_common::math::Real;
use printhor_qfplib::*;

// A dependency links `alloc`; nothing here allocates
struct NoAllocator;

// SAFETY: it never hands out memory (a null pointer: the allocation fails)
unsafe impl core::alloc::GlobalAlloc for NoAllocator {
    unsafe fn alloc(&self, _layout: core::alloc::Layout) -> *mut u8 {
        core::ptr::null_mut()
    }

    unsafe fn dealloc(&self, _ptr: *mut u8, _layout: core::alloc::Layout) {}
}

#[global_allocator]
static ALLOCATOR: NoAllocator = NoAllocator;

// --- Semihosting (ARM's `bkpt 0xAB`: qemu's `-semihosting`) ---

fn semihosting(operation: u32, argument: usize) {
    // SAFETY: a semihosting call, which qemu serves
    unsafe {
        core::arch::asm!("bkpt 0xAB", inout("r0") operation => _, in("r1") argument, options(nostack));
    }
}

struct Console;

impl Write for Console {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        // SYS_WRITE0 (0x04): a NUL-terminated string to the debug console (qemu's standard output)
        for chunk in s.as_bytes().chunks(63) {
            let mut text = [0u8; 64];
            text[..chunk.len()].copy_from_slice(chunk);
            semihosting(0x04, text.as_ptr() as usize);
        }
        Ok(())
    }
}

macro_rules! say {
    ($($arg:tt)*) => {{
        let _ = writeln!(Console, $($arg)*);
    }};
}

/// SYS_EXIT (0x18): ADP_Stopped_ApplicationExit (qemu's status 0), else a run time error (1)
fn exit(passed: bool) -> ! {
    semihosting(0x18, if passed { 0x20026 } else { 0x20023 });
    loop {
        core::hint::spin_loop();
    }
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    say!("PANIC: {}", info);
    exit(false)
}

// --- Inputs ---

/// xorshift64*
struct Random(u64);

impl Random {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    fn word(&mut self) -> u32 {
        (self.next() >> 32) as u32
    }

    /// A float of any exponent (any bits: also zeros, denormals, infinities and NaNs) or, half of
    /// the times, of a binary exponent within ±`e`
    fn f32(&mut self, e: u32) -> f32 {
        let bits = self.word();
        match self.word() & 1 {
            0 => f32::from_bits(bits),
            _ => {
                let exponent = (self.word() % (2 * e + 1)) as i32 - e as i32;
                f32::from_bits(bits & 0x807F_FFFF | ((127 + exponent) as u32) << 23)
            }
        }
    }

    fn f64(&mut self, e: u32) -> f64 {
        let bits = self.next();
        match self.word() & 1 {
            0 => f64::from_bits(bits),
            _ => {
                let exponent = (self.word() % (2 * e + 1)) as i64 - e as i64;
                f64::from_bits(bits & 0x800F_FFFF_FFFF_FFFF | ((1023 + exponent) as u64) << 52)
            }
        }
    }

    /// Uniform in [lo, hi)
    fn within(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * ((self.next() >> 11) as f64 / (1u64 << 53) as f64)
    }
}

/// Inside Qfplib's domain: zero or normal (no denormal, infinity or NaN)
fn plain(x: f32) -> bool {
    x == 0.0 || x.is_normal()
}

fn plain64(x: f64) -> bool {
    x == 0.0 || x.is_normal()
}

// --- Bookkeeping ---

struct Check {
    name: &'static str,
    cases: u32,
    failures: u32,
    /// The largest error (ulps or absolute, by check), for the error bound checks
    worst: f64,
}

impl Check {
    fn new(name: &'static str) -> Self {
        Self { name, cases: 0, failures: 0, worst: 0.0 }
    }

    /// One case: shown when it fails (the first few)
    fn case(&mut self, ok: bool, details: impl FnOnce() -> (f64, f64, f64, f64)) {
        self.cases += 1;
        if !ok {
            self.failures += 1;
            if self.failures <= 4 {
                let (a, b, got, expected) = details();
                say!("  {} FAILS: ({:e}, {:e}) -> {:e}, expected {:e}", self.name, a, b, got, expected);
            }
        }
    }

    /// An error measure, within `bound`
    fn error(&mut self, error: f64, bound: f64, input: f64) {
        self.cases += 1;
        if error > self.worst {
            self.worst = error;
        }
        if error.is_nan() || error > bound {
            self.failures += 1;
            if self.failures <= 4 {
                say!("  {} FAILS: input {:e}, error {:e} (bound {:e})", self.name, input, error, bound);
            }
        }
    }

    fn report(&self, failed: &mut bool) {
        match self.worst > 0.0 {
            true => say!("{:28} {:7} cases {:5} failures  worst {:.3e}", self.name, self.cases, self.failures, self.worst),
            false => say!("{:28} {:7} cases {:5} failures", self.name, self.cases, self.failures),
        }
        *failed |= self.failures > 0 || self.cases == 0;
    }
}

/// The error of `got` in units of the last place of `expected` (in f32)
fn ulps(got: f32, expected: f64) -> f64 {
    let e = expected as f32;
    if !e.is_finite() || e == 0.0 {
        return libm::fabs(got as f64 - expected) / f32::MIN_POSITIVE as f64;
    }
    let ulp = f32::from_bits((e.abs().to_bits() & 0x7F80_0000).max(24 << 23) - (23 << 23)) as f64;
    libm::fabs(got as f64 - expected) / ulp
}

/// The error of `got` in units of the last place of `max(|expected|, 1)` (2^-23): ulps away from
/// the zeros of a function, an absolute error near them (where ulps blow up)
fn scaled(got: f32, expected: f64) -> f64 {
    libm::fabs(got as f64 - expected) / (libm::fmax(libm::fabs(expected), 1.0) * f32::EPSILON as f64)
}

// --- The checks ---

const N: u32 = 40_000;

#[entry]
fn main() -> ! {
    let mut rng = Random(0x9E37_79B9_7F4A_7C15);
    let mut failed = false;
    say!("Qfplib-M0 on an emulated Cortex-M0: {} cases per check", N);

    // The four operations, correctly rounded: bit for bit with the compiler's
    {
        type Op = (&'static str, fn(f32, f32) -> f32, fn(f32, f32) -> f32);
        let ops: [Op; 4] = [
            ("qfp_fadd", qfp_fadd, |a, b| a + b),
            ("qfp_fsub", qfp_fsub, |a, b| a - b),
            ("qfp_fmul", qfp_fmul, |a, b| a * b),
            ("qfp_fdiv", qfp_fdiv, |a, b| a / b),
        ];
        for (name, qfp, reference) in ops {
            let mut check = Check::new(name);
            while check.cases < N {
                let (a, b) = (rng.f32(40), rng.f32(40));
                let expected = reference(a, b);
                if plain(a) && plain(b) && (plain(expected) || expected.is_infinite()) {
                    let got = qfp(a, b);
                    check.case(got.to_bits() == expected.to_bits(), || (a as f64, b as f64, got as f64, expected as f64));
                }
            }
            check.report(&mut failed);
        }
        type Op64 = (&'static str, fn(f64, f64) -> f64, fn(f64, f64) -> f64);
        let ops: [Op64; 4] = [
            ("qfp_dadd", qfp_dadd, |a, b| a + b),
            ("qfp_dsub", qfp_dsub, |a, b| a - b),
            ("qfp_dmul", qfp_dmul, |a, b| a * b),
            ("qfp_ddiv", qfp_ddiv, |a, b| a / b),
        ];
        for (name, qfp, reference) in ops {
            let mut check = Check::new(name);
            while check.cases < N / 2 {
                let (a, b) = (rng.f64(300), rng.f64(300));
                let expected = reference(a, b);
                if plain64(a) && plain64(b) && (plain64(expected) || expected.is_infinite()) {
                    let got = qfp(a, b);
                    check.case(got.to_bits() == expected.to_bits(), || (a, b, got, expected));
                }
            }
            check.report(&mut failed);
        }
    }

    // The square roots, correctly rounded: bit for bit with libm's (also correctly rounded)
    {
        let mut check = Check::new("qfp_fsqrt");
        while check.cases < N {
            let a = rng.f32(60).abs();
            if plain(a) {
                let (got, expected) = (qfp_fsqrt(a), libm::sqrtf(a));
                check.case(got.to_bits() == expected.to_bits(), || (a as f64, 0.0, got as f64, expected as f64));
            }
        }
        check.report(&mut failed);
        let mut check = Check::new("qfp_dsqrt");
        while check.cases < N / 2 {
            let a = rng.f64(600).abs();
            if plain64(a) {
                let (got, expected) = (qfp_dsqrt(a), libm::sqrt(a));
                check.case(got.to_bits() == expected.to_bits(), || (a, 0.0, got, expected));
            }
        }
        check.report(&mut failed);
    }

    // The comparisons: the order of the compiler's (−0 equals +0)
    {
        let mut check = Check::new("qfp_fcmp");
        while check.cases < N {
            let a = rng.f32(10);
            // Equal and opposite values too
            let b = match rng.word() % 4 {
                0 => a,
                1 => -a,
                _ => rng.f32(10),
            };
            if plain(a) && plain(b) {
                let expected = a.partial_cmp(&b).map_or(9, |o| o as i32);
                let got = qfp_fcmp(a, b);
                check.case(got == expected, || (a as f64, b as f64, got as f64, expected as f64));
            }
        }
        check.report(&mut failed);
        let mut check = Check::new("qfp_dcmp");
        while check.cases < N / 2 {
            let a = rng.f64(10);
            let b = if rng.word().is_multiple_of(4) { a } else { rng.f64(10) };
            if plain64(a) && plain64(b) {
                let expected = a.partial_cmp(&b).map_or(9, |o| o as i32);
                let got = qfp_dcmp(a, b);
                check.case(got == expected, || (a, b, got as f64, expected as f64));
            }
        }
        check.report(&mut failed);
    }

    // The conversions: bit for bit with `as` (rounded to nearest, truncated and saturated) and floor
    {
        let mut check = Check::new("int conversions to float");
        while check.cases < N {
            let (i, l) = (rng.word() as i32 >> (rng.word() % 32), rng.next() as i64 >> (rng.word() % 64));
            let q = rng.next() as i64 >> (rng.word() % 64);
            let pairs = [
                (qfp_int2float(i), i as f32),
                (qfp_uint2float(i as u32), i as u32 as f32),
                (qfp_int642float(l), l as f32),
                (qfp_uint642float(l as u64), l as u64 as f32),
                (qfp_fix642float(q, 32), q as f32 * (1.0 / 4_294_967_296.0)),
                (qfp_fix2float(i, 16), i as f32 * (1.0 / 65_536.0)),
            ];
            for (got, expected) in pairs {
                check.case(got.to_bits() == expected.to_bits(), || (l as f64, i as f64, got as f64, expected as f64));
            }
            let pairs = [(qfp_int2double(i), i as f64), (qfp_int642double(l), l as f64)];
            for (got, expected) in pairs {
                check.case(got.to_bits() == expected.to_bits(), || (l as f64, i as f64, got, expected));
            }
        }
        check.report(&mut failed);
        let mut check = Check::new("float conversions to int");
        while check.cases < N {
            let a = rng.f32(70);
            if !plain(a) {
                continue;
            }
            let pairs = [
                (qfp_float2int_z(a) as i64, a as i32 as i64),
                (qfp_float2int64_z(a), a as i64),
                (qfp_float2int(a) as i64, libm::floorf(a) as i32 as i64),
                (qfp_float2int64(a), libm::floorf(a) as i64),
                (qfp_float2uint(a) as i64, libm::floorf(a) as u32 as i64),
                (qfp_float2fix64(a, 32), libm::floor(a as f64 * 4_294_967_296.0) as i64),
            ];
            for (got, expected) in pairs {
                check.case(got == expected, || (a as f64, 0.0, got as f64, expected as f64));
            }
        }
        check.report(&mut failed);
        let mut check = Check::new("float/double conversions");
        while check.cases < N {
            let (a, d) = (rng.f32(120), rng.f64(120));
            if plain(a) {
                let (got, expected) = (qfp_float2double(a), a as f64);
                check.case(got.to_bits() == expected.to_bits(), || (a as f64, 0.0, got, expected));
            }
            let expected = d as f32;
            if plain64(d) && plain(expected) {
                let got = qfp_double2float(d);
                check.case(got.to_bits() == expected.to_bits(), || (d, 0.0, got as f64, expected as f64));
            }
        }
        check.report(&mut failed);
    }

    // The transcendental functions: ~1 ulp, against libm in double precision (see [scaled]). The
    // tangent's error as one in its argument (`Δtan/(1 + tan²)`: it is ill-conditioned near its
    // poles). The exponential down to −13 only: below, Qfplib's single precision one is off just
    // below the powers of two (the backend takes the double precision one there: checked below)
    {
        let mut sin = Check::new("qfp_fsin (scaled ulps)");
        let mut cos = Check::new("qfp_fcos (scaled ulps)");
        let mut tan = Check::new("qfp_ftan (argument ulps)");
        let mut atan2 = Check::new("qfp_fatan2 (scaled ulps)");
        let mut exp = Check::new("qfp_fexp (ulps)");
        let mut ln = Check::new("qfp_fln (scaled ulps)");
        for _ in 0..N {
            let x = rng.within(-128.0, 128.0) as f32;
            sin.error(scaled(qfp_fsin(x), libm::sin(x as f64)), 4.0, x as f64);
            cos.error(scaled(qfp_fcos(x), libm::cos(x as f64)), 4.0, x as f64);
            let t = libm::tan(x as f64);
            let argument_error = libm::fabs(qfp_ftan(x) as f64 - t) / (1.0 + t * t);
            tan.error(argument_error / f32::EPSILON as f64, 4.0, x as f64);
            let (y, z) = (rng.f32(20), rng.f32(20));
            if plain(y) && plain(z) {
                atan2.error(scaled(qfp_fatan2(y, z), libm::atan2(y as f64, z as f64)), 4.0, y as f64);
            }
            let e = rng.within(-13.0, 88.0) as f32;
            exp.error(ulps(qfp_fexp(e), libm::exp(e as f64)), 4.0, e as f64);
            let l = rng.f32(120).abs();
            if l.is_normal() {
                ln.error(scaled(qfp_fln(l), libm::log(l as f64)), 4.0, l as f64);
            }
        }
        for check in [sin, cos, tan, atan2, exp, ln] {
            check.report(&mut failed);
        }
    }

    // The backend (`Real`): its rounding, conversions and functions against the f32 backend's
    // expressions (compiler-builtins, libm)
    {
        let r = Real::from_f32;
        let mut rounding = Check::new("Real round/floor/ceil");
        let mut q32 = Check::new("Real to_q32/from_q32");
        let mut ints = Check::new("Real to_i32/to_i64/int");
        let mut ops = Check::new("Real ops/cmp/min/max/sign");
        let mut sqrt = Check::new("Real sqrt");
        let mut lit = Check::new("Real from_lit/powi");
        while rounding.cases < N {
            let a = rng.f32(30);
            let b = rng.f32(30);
            if !plain(a) || !plain(b) {
                continue;
            }
            // `==`: the sign of a zero result may differ (−0.3 rounds to +0 here)
            for (got, expected) in [
                (r(a).round().inner(), libm::roundf(a)),
                (r(a).floor().inner(), libm::floorf(a)),
                (r(a).ceil().inner(), libm::ceilf(a)),
                (r(a + 0.5).round().inner(), libm::roundf(a + 0.5)),
            ] {
                rounding.case(got == expected, || (a as f64, 0.0, got as f64, expected as f64));
            }
            // Q32: around the threshold of 2^-9 too
            let t = f32::from_bits(a.to_bits() & 0x807F_FFFF | (((rng.word() % 60) + 127 - 45) << 23));
            for x in [a, t] {
                let (got, expected) = (r(x).to_q32(), libm::roundf(x * 4_294_967_296.0) as i64);
                q32.case(got == expected, || (x as f64, 0.0, got as f64, expected as f64));
            }
            let q = rng.next() as i64 >> (rng.word() % 64);
            let (got, expected) = (Real::from_q32(q).inner(), q as f32 * (1.0 / 4_294_967_296.0));
            q32.case(got.to_bits() == expected.to_bits(), || (q as f64, 0.0, got as f64, expected as f64));
            let wide = rng.f32(70);
            if plain(wide) {
                let in_i32 = (-2_147_483_648.0..2_147_483_648.0).contains(&wide);
                let in_i64 = (-9.223_372e18..9.223_372e18).contains(&wide);
                let cases = [
                    (r(wide).to_i32().map(i64::from), in_i32.then_some(wide as i32 as i64)),
                    (r(wide).to_i64(), in_i64.then_some(wide as i64)),
                    (Some(r(wide).int()), Some(wide as i64)),
                ];
                for (got, expected) in cases {
                    ints.case(got == expected, || (wide as f64, 0.0, got.unwrap_or(-1) as f64, expected.unwrap_or(-1) as f64));
                }
            }
            let expected_cmp = a.partial_cmp(&b);
            let sign = if a.is_sign_negative() { -1.0 } else { 1.0 };
            let results = [
                (r(a) + r(b)).inner().to_bits() == (a + b).to_bits() || !plain(a + b),
                (r(a) * r(b)).inner().to_bits() == (a * b).to_bits() || !plain(a * b),
                (r(a) / r(b)).inner().to_bits() == (a / b).to_bits() || !plain(a / b),
                r(a).partial_cmp(&r(b)) == expected_cmp,
                (r(a) < r(b)) == (a < b) && (r(a) >= r(b)) == (a >= b) && (r(a) == r(b)) == (a == b),
                r(a).max(r(b)).inner() == a.max(b) && r(a).min(r(b)).inner() == a.min(b),
                r(a).clamp(r(-1.0), r(1.0)).inner() == a.clamp(-1.0, 1.0),
                r(a).sign().inner() == sign,
                r(a).is_zero() == (a == 0.0) && r(a).is_defined_positive() == (a > 0.0),
                r(a).abs().inner() == a.abs() && (r(a).recip().inner().to_bits() == (1.0 / a).to_bits() || !plain(1.0 / a)),
            ];
            for (k, ok) in results.into_iter().enumerate() {
                ops.case(ok, || (a as f64, b as f64, k as f64, 0.0));
            }
            let got = r(a).sqrt().map(|s| s.inner());
            let expected = (a >= 0.0).then(|| libm::sqrtf(a));
            sqrt.case(got.map(f32::to_bits) == expected.map(f32::to_bits), || (a as f64, 0.0, got.unwrap_or(-1.0) as f64, expected.unwrap_or(-1.0) as f64));
            let num = rng.next() as i64 >> (rng.word() % 64);
            let scale = rng.word() % 14;
            let expected = num as f32 / num_traits_powi(10.0, scale as i32);
            let got = Real::from_lit(num, scale).inner();
            lit.case(got.to_bits() == expected.to_bits(), || (num as f64, scale as f64, got as f64, expected as f64));
            let n = (rng.word() % 21) as i32 - 10;
            let base = rng.within(0.5, 2.0) as f32;
            let (got, expected) = (r(base).powi(n).inner(), num_traits_powi(base, n));
            lit.case(got.to_bits() == expected.to_bits(), || (base as f64, n as f64, got as f64, expected as f64));
        }
        for check in [rounding, q32, ints, ops, sqrt, lit] {
            check.report(&mut failed);
        }

        let mut functions = Check::new("Real sin/cos (any angle)");
        let mut acos = Check::new("Real acos");
        let mut cbrt = Check::new("Real cbrt (ulps)");
        for _ in 0..N / 4 {
            let x = rng.within(-10_000.0, 10_000.0) as f32;
            // Beyond ±128 the backend reduces the angle: within a few ulps of the angle
            let bound = 1e-6 + libm::fabs(x as f64) * 2e-8;
            functions.error(libm::fabs(r(x).sin().inner() as f64 - libm::sin(x as f64)), bound, x as f64);
            functions.error(libm::fabs(r(x).cos().inner() as f64 - libm::cos(x as f64)), bound, x as f64);
            let c = rng.within(-1.0, 1.0) as f32;
            acos.error(scaled(r(c).acos().inner(), libm::acos(c as f64)), 4.0, c as f64);
            let v = rng.f32(60);
            if v.is_normal() {
                cbrt.error(ulps(r(v).cbrt().inner(), libm::cbrt(v as f64)), 1.0, v as f64);
            }
        }
        // The exponential through the backend: every f32 within ±1000 ulps of each binade boundary
        // of the result (`x = k·ln 2`), where Qfplib's single precision one fails below −13.86
        let mut exp = Check::new("Real exp (binade edges)");
        for k in (-125i32..=127).filter(|k| *k != 0) {
            let edge = (k as f64 * core::f64::consts::LN_2) as f32;
            let mut x = f32::from_bits(edge.to_bits() - 1000);
            for _ in 0..2000 {
                exp.error(ulps(r(x).exp().inner(), libm::exp(x as f64)), 1.0, x as f64);
                x = f32::from_bits(x.to_bits() + 1);
            }
        }
        exp.report(&mut failed);
        // Beyond ±1 the arccosine is that of ±1
        acos.case(r(1.5).acos().inner() == 0.0 && r(-1.5).acos().inner() == r(-1.0).acos().inner(), || (1.5, -1.5, 0.0, 0.0));
        for check in [functions, acos, cbrt] {
            check.report(&mut failed);
        }
    }

    say!("Real's Debug: {:?} {:?} {:?} {:?}", Real::from_f32(0.1), Real::from_f32(-21.73), Real::from_f32(1e-7), Real::from_f32(123456.7));
    say!("{}", if failed { "FAILED" } else { "PASSED" });
    exit(!failed)
}

/// `FloatCore::powi` of num-traits (exponentiation by squaring), with the compiler's operations
fn num_traits_powi(x: f32, n: i32) -> f32 {
    let mut base = if n < 0 { 1.0 / x } else { x };
    let mut exp = n.unsigned_abs();
    if exp == 0 {
        return 1.0;
    }
    while exp & 1 == 0 {
        base = base * base;
        exp >>= 1;
    }
    let mut acc = base;
    while exp > 1 {
        exp >>= 1;
        base *= base;
        if exp & 1 == 1 {
            acc *= base;
        }
    }
    acc
}
