# printhor-qfplib

[Qfplib-M0-full](https://www.quinapalus.com/qfplib-m0-full.html), by Mark Owen: IEEE 754 single and
double precision arithmetic for the Cortex-M0 and M0+ (ARMv6-M), hand-written in assembly, with
zero-cost Rust bindings. It is the float arithmetic of printhor's `float-point-f32-qfplib-impl` math
backend (`printhor-hwa-common`), for the boards with a Cortex-M0+ (SKR Mini E3 V3, RP2040).

On an MCU without FPU every float operation is a call to a software routine. The compiler's
(compiler-builtins) are portable Rust; Qfplib's are written for the Thumb-1 instruction set. Its
author's cycle counts, against GCC's library:

| Routine     | Qfplib-M0-full | GCC  |
|-------------|----------------|------|
| `qfp_fadd`  | 76             | 102  |
| `qfp_fmul`  | 62             | 166  |
| `qfp_fdiv`  | 83             | 475  |
| `qfp_fsqrt` | 67             | 460  |
| `qfp_fsin`  | 584            | 3300 |
| `qfp_fexp`  | 261            | 1930 |
| `qfp_dmul`  | 163            | 377  |
| `qfp_ddiv`  | 200            | 1190 |

## Licence

**GPL v2 only**, as Qfplib (`LICENCE`): unlike the other crates of printhor (MIT). A program that
links this crate is a work based on Qfplib, covered by the GPL v2 as a whole: a printhor firmware built
with `float-point-f32-qfplib-impl` must be distributed under the GPL v2 (its MIT code is compatible).
The other math backends do not link it.

## Contents

- `asm/qfplib-m0-full.s`, `asm/qfplib-m0-full.h` and `LICENCE`: release 20240105, unmodified
  (`qfplib-m0-full-20240105.tar.gz`, SHA-256
  `3f8201d0f8d40392be4290ddc1a4d4ff5394db8c2003654c2254e8519d0ab4d2`).
- `src/lib.rs`: the bindings, one function per routine with its name and C prototype. Each one is a
  `bl` to the routine (the code of a call to the compiler's routines), declared pure to the compiler
  (no memory, no static storage), which may then drop, merge or move the calls as it does with its own
  float operations.
- `build.rs`: the source in the syntax of LLVM's assembler, which `global_asm!` uses (no GNU toolchain
  needed). GNU as accepts three spellings that LLVM's does not, rewritten as equivalents:
  `ldr rX,=#imm` as `ldr rX,=imm`, `rsbs rX,#0` as `rsbs rX,rX,#0`, and `adr rX,label±offset` through a
  local symbol (`.set`).
- `qemu-check/`: the check on an emulated Cortex-M0 (below).

## Targets

`thumbv6m-none-eabi` (Cortex-M0, M0+) and `thumbv8m.base-none-eabi` (Cortex-M23). The crate does not
build for the other Arm targets (with an FPU, or on a Cortex-M3/M4/M7, the compiler's float operations
are the ones to use) and is empty elsewhere (the host).

## Deviations from IEEE 754

Those of the library: NaNs are converted to infinities and denormals are flushed to zero, on input and
on output; the single precision trigonometric functions need an argument within ±128 (the double
precision ones, ±1024). The addition, subtraction, multiplication, division and square root are
correctly rounded (the compiler's results); the other functions are accurate to about 1 ulp.

**A defect of `qfp_fexp`** (release 20240105), found by the check: from `x = −20·ln 2` (−13.86)
down, in narrow windows just below each `x = k·ln 2`, it returns `2^k·(1 + ε)` where `2^k·(1 − ε')` is
due, up to 5·10⁻³ relative (`qfp_fexp(−72.0897)`, bits `0xc2902df2`: `0x0b80005e`, 4.9304·10⁻³²,
for 4.9184·10⁻³²). The double precision `qfp_dexp` is exact there; printhor's backend uses it below −13.

## Checks

The assembly, against GNU as: the source as released, assembled by GNU as, and the rewritten one,
assembled by LLVM's (rustc), link to the same bytes (5928) with the 64 symbols at the same addresses
(from this directory):

```shell
arm-none-eabi-as -mcpu=cortex-m0plus -mthumb asm/qfplib-m0-full.s -o gnu.o
cargo rustc -p printhor-qfplib --target thumbv6m-none-eabi --target-dir /tmp/qfp -- --emit=obj
arm-none-eabi-ld -e 0 -Ttext=0x08000000 gnu.o -o gnu.elf
arm-none-eabi-ld -e 0 -Ttext=0x08000000 $(find /tmp/qfp -name 'printhor_qfplib*.o') -o llvm.elf
arm-none-eabi-objcopy -O binary -j .text gnu.elf gnu.bin
arm-none-eabi-objcopy -O binary -j .text llvm.elf llvm.bin
cmp gnu.bin llvm.bin
```

The routines and the backend, on qemu's BBC micro:bit (an nRF51822, Cortex-M0), against the
compiler's soft-float and libm (`qemu-system-arm` needed; ~10 s, exit status 0 when every check
passes). From this directory:

```shell
cd qemu-check
cargo run --release
```

- Bit for bit: the four operations and the square roots in single and double precision, the
  conversions, the comparisons (random operands, denormals and NaNs left out), and the backend's
  operations, rounding (`round`, `floor`, `ceil`), Q32 conversions, integer conversions, `from_lit`
  and `powi` against the f32 backend's expressions.
- Within bounds: the transcendental functions against libm in double precision (sine, cosine and
  arctangent ~1.4 ulp, the tangent as an error in its argument, the exponential and the logarithm),
  the backend's exponential around every binade boundary of its result, the trigonometric functions
  beyond ±128 (reduced by whole turns), the arccosine and the cube root.
