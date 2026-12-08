# SKR Mini E3 V3 — step generation performance

Which interpolation and sampling frequencies give this board the best combination of **speed** and
**step signal quality**. Measured on 2026-11-27 on the board (STM32G0B1RE: Cortex-M0+ at 64 MHz,
no FPU), mounted on an Ender-3.

## Recommendation

| Profile | Interpolation `STEP_PLANNER_CLOCK_FREQUENCY` | Sampling `MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY` | Step queue `U_SEGMENT_QUEUE_SIZE` | Max feed rate¹ | Step timing jitter² at 150 / 300 mm/s | Step ticker CPU³ |
|---|---|---|---|---|---|---|
| **Smooth motion (default)** | **40 kHz** | **125 Hz** | **16** (128 ms) | 500 mm/s | 30 % / 60 % | 22 % |
| Finer step timing | 50 kHz | 125 Hz | 16 (128 ms) | 625 mm/s | 24 % / 48 % | 27 % |
| Previous | 50 kHz | 250 Hz | 10 (40 ms) | 625 mm/s | 24 % / 48 % | 27 % |

¹ One step per tick and motor, at 80 steps/mm (10 units/mm × 8 micro-steps).
² Peak-to-peak variation of the step interval (one tick), relative to the step period.
³ Ticker running with the machine idle, default build (without `motion-metrics`, which raises it
to 35 % at 40 kHz and 44 % at 50 kHz). Measured as described in [Method](#method).

**40 kHz / 125 Hz with 16 windows of step queue is the optimum for this board, and its default
(cartesian kinematics)**. On this 64 MHz Cortex-M0+ without FPU, **the CPU is the limit, not the
frequencies**. In a curve made of short segments, the planner, the step windows and the step ticker
together need more CPU than the MCU has. The step queue then runs dry, and the motors stop in the
middle of a move (ticker stalls). For quality on this MCU, the stalls matter far more than the step
timing resolution, so the default spends the least CPU that still keeps the step train faithful:

- 125 Hz sampling: the steps follow the S-curve within 0.75 % of a step period. At 100 Hz the error
  was 21 % with 1250 mm/s² and 40000 mm/s³ (the PrusaSlicer MK3 profile). It costs half the CPU
  of 250 Hz on long moves.
- 40 kHz interpolation: it frees 5.5 points of CPU compared with 50 kHz (9 with `motion-metrics`), and
  allows 500 mm/s, above what an Ender-3 can do. The step timing is 25 % coarser. At the usual print
  speeds the jitter is 20-40 %, which the TMC2209 interpolation (MicroPlyer, on for every axis)
  smooths.
- 16 windows of step queue (128 ms): they cover the longest look-ahead chaining measured (~115 ms on
  dense curves). They cost 768 bytes of RAM over 10 windows.
- `motion-metrics` is off by default: its two time reads per tick cost ~3.4 µs on the M0+.

Long moves at 300 mm/s run with no stall and at their planned speed with every setting. On curves
of short segments, the default stalls the least and runs the fastest of the settings measured (with
`motion-metrics`):

| Workload | Previous (50 kHz / 250 Hz / 10) | Finer step timing (50 kHz / 125 Hz / 16) | Default (40 kHz / 125 Hz / 16) |
|---|---|---|---|
| `poly055` (0.55 mm chords at 116 mm/s) | 144 stalls (3.1 s), 42 mm/s | 21 stalls (1.8 s), 53 mm/s | 16 stalls (1.6 s), 56 mm/s |
| `poly1` (1 mm chords at 300 mm/s) | 122 stalls (4.6 s), 60 mm/s | 18 stalls (2.1 s), 24 mm/s⁴ | 17 stalls (1.4 s), 76 mm/s |
| `poly02` (0.2 mm chords at 100 mm/s) | 195 stalls (0.6 s), 27 mm/s | 35 stalls (2.6 s), 24 mm/s | 39 stalls (1.3 s), 31 mm/s |

⁴ Throughput slowdown lock-in, not related to the frequencies (see [Open points](#open-points)).

The Core-XY configuration keeps 50 kHz, because its motors run up to √2 times faster than the head
on diagonals. It was not measured.

Avoid these settings:

- Sampling at 200 Hz or more: the step windows take half the CPU or more on long moves (51 % at
  200 Hz, 64 % at 250 Hz). On curves, the ticker stalls 122-195 times per curve at 250 Hz.
- Sampling at 100 Hz: the starts of the S-curves are off by up to 21 % of a step period.
- A step queue shorter than ~120 ms (`U_SEGMENT_QUEUE_SIZE` / sampling frequency): the chaining runs
  of the planner outlast it.
- Interpolation above 50 kHz: at ~5.4 µs per tick, the ticker would take ~34 % of the CPU at
  62.5 kHz and ~54 % at 100 kHz (from the measured cost per tick).
- `motion-metrics` in printing builds: enable it only to diagnose (`M800`).

The other profiles are build-time overrides. The frequencies and the queue size are `const_env`
items, and cargo does not rebuild when an environment variable changes, so touch the board module
(or run `cargo clean -p printhor-hwi_skr_mini_e3`) first. `SKR_FDM` holds the features of the
`skr_mini_e3_v3_fdm` profile the measurements below were made with (removed in 0.0.5, when the
board profiles became `skr_mini_e3_v3_base` plus the machine):

```shell
SKR_FDM=skr_mini_e3_v3_base,cartessian-fdm,with-motion-chaining,with-arcs,with-beziers,with-trinamic,with-probe,with-print-job,sd-card-uses-spi,with-ps-on,with-eeprom,marlin-compat,with-defmt
touch hwi-boards/printhor-hwi_skr_mini_e3/src/board_stm32g0/mod.rs
STEP_PLANNER_CLOCK_FREQUENCY=50000 MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY=125 U_SEGMENT_QUEUE_SIZE=16 \
DEFMT_LOG=info MACHINE_TYPE=CBR3DPrinter SERIAL_PORT2_BAUD_RATE=250000 \
RUSTFLAGS='--cfg board="skr_mini_e3_v3"' \
cargo run --profile release-opt --no-default-features \
  --features $SKR_FDM,with-pressure-advance,with-input-shaping \
  --target thumbv6m-none-eabi --bin printhor
```

Add `motion-metrics` to the features to diagnose with `M800`. With the defaults, the boot log shows
`SYST reload set to 1599 (40000 Hz)` and `Segment sampling: 125 Hz (8000 us period). Micro-segment
interpolation: 40000 Hz (25 us period)`.

### Open points

1. **The planner is the bottleneck on dense curves.** With the 40-move look-ahead, it takes
   ~5.5 ms per move (up to ~180 moves per second), and its chaining runs hold the CPU for up to
   ~115 ms. The throughput slowdown then caps the short segments: ~25 mm/s for 0.2 mm chords and
   ~55 mm/s for 0.55 mm chords. A shorter look-ahead (`SEGMENT_QUEUE_SIZE`) or a cheaper or
   yielding chaining would raise this cap. That is planner work, beyond the frequencies.
2. **Intermittent slowdown lock-in.** In 3 of 8 runs, the 1 mm curve ran at ~24 mm/s instead of
   ~70 mm/s (30-36 s instead of 10-14 s), with no relation to the frequencies. The speed of the
   throughput slowdown only rises 2 % per move, so it can stay low. This is to be investigated.

## Code in RAM (`motion-in-ram`)

Added on 2026-12-08, on by default (`skr_mini_e3_v3_base`, `firmwares/P3Steel-skr_mini_e3_v3.conf`).
Not measured on the board yet: see [A/B test](#ab-test) below.

**Why.** The flash of the STM32G0B1 has two wait states at 64 MHz. Its prefetch hides them on
straight-line code, but the firmware only turns it on while the whole code (up to `__etext`) sits in
the first flash bank: with the code in both banks, the prefetch can fetch wrong instructions
(dual-bank errata ES0548 2.2.10, see `board_stm32g0/mod.rs`). Past 256 KB the prefetch stays off,
every instruction fetch stalls, and the whole firmware runs about twice as slow. Without this
feature the code of a P3Steel build ends 13.8 KB before the second bank. Mesh leveling leaves 136
bytes, and the diagnostics (`motion-metrics`, `mcu-bench`) 636 bytes. With both, the code crosses
into the second bank by 11 KB, and every cost that `M800` and `M801` report doubles.

**What.** `skr_mini_e3_v3/ram_code.x` places the hot paths of the motion in RAM, which has no wait
states:

- the step interrupt (`step-isr-in-ram`, which the feature turns on);
- the planner chaining and the motion profiles;
- the step windows (sampling, interpolation, pressure advance, input shaping);
- `Real` and the vector math;
- the step and direction pins, and the end-stops;
- compiler-builtins: the soft-float, integer division, `memcpy` and `memset` routines.

Two effects:

- These paths run without flash stalls, whether the prefetch is on or not.
- `.text` shrinks by ~40 KB, so the rest of the code stays well inside the first bank, with the
  prefetch on.

| Build (P3Steel conf) | Code before bank 2 | `.text` | `.ram_code` + `.data` | Static RAM (of 128 KB) | Flash image |
|---|---|---|---|---|---|
| Without `motion-in-ram` | 13800 B | 239960 B | 0 + 596 B | 38.4 KB | 254216 B |
| With `motion-in-ram` | 54020 B | 199740 B | 39400 + 2908 B | 79.2 KB | 255708 B (+1492) |
| + `motion-metrics`, `mcu-bench`, mesh leveling, 128 windows, without | −11020 B (prefetch off) | 264780 B | 0 + 772 B | 55.0 KB | — |
| + the same, with | 33008 B | 220752 B | 43600 + 3276 B | 100.1 KB | — |

The static RAM leaves ~28 KB to the stack in the diagnostic build, ~49 KB in the default one. Without the feature, the
image is identical to that of a build without these changes.

**How.**

- `ram_code.x` selects the input sections by their (v0 mangled) names, and compiler-builtins by its
  archive (some of its sections are named after the function, unmangled).
- It defines an output section `.ram_code` (`> RAM AT> FLASH`) right after `.data`. cortex-m-rt's
  start-up copy of `.data` (up to `__edata`) then copies it too.
- printhor's `build.rs` appends it to the board's `memory.x`. It can't be a script of its own after
  `link.x`: the linker gives each input section to the first rule in script order that matches it,
  and `link.x`'s `.text` would take them all. `memory.x` is included at the top of `link.x`.
- The entry points of the windows, the profiles and the chaining are `#[inline(never)]` with the
  feature. They stay functions of their own that the script can place, instead of being inlined
  into a caller in flash.
- The calls between flash and RAM go through veneers the linker adds
  (`__Thumbv6MABSLongThunk_*`): the 1.5 KB of flash above, a few cycles per call. The calls back
  from RAM into flash are cold: panics, formatting, the PWM, task wake-ups.
- About 3-4 KB of cold code comes along because it shares a module with the hot code (e.g. the
  `Debug` formatting of `Real`, `atan2`).

**Maintenance.** The selection is by name. After renaming a module or a type on these paths,
check the placement. The CI (`.github/workflows/rust.yml`, *SKR Mini E3 V3 flash layout*) fails if
a function of each group is not in RAM. To list the functions in flash that are worth placing:
`llvm-nm -C --size-sort target/thumbv6m-none-eabi/release-opt/printhor`; RAM is 0x2000_0000 and up.

### A/B test

Build the firmware twice: as it is, and with `motion-in-ram` removed from the features (for example
from the `FEATURES` of the conf). Run `M801` on each, with the machine idle and parked. Compare
`f32 add`, `f32 mul`, `window sample+interp` and `chaining (pen, batched)`. Then run the same job
with `motion-metrics` on each, compare `M800`'s `lock.avg`, `interp.avg` and stalls, and check that
the job times match or improve.

## What each frequency controls

**Interpolation** (`STEP_PLANNER_CLOCK_FREQUENCY`) is the rate of the step ticker (SysTick
interrupt). On each tick the second-order DDA of every axis decides whether a step is due.

- Max feed rate = frequency / steps per mm, because there is at most one step (pin toggle, TMC
  `dedge`) per tick and motor.
- Every step lands on the tick grid, so the step interval jitters by one tick.
- The cost is ~5.4 µs per tick, and ~8.8 µs with `motion-metrics`, whose two time reads per tick
  are expensive on the M0+.
- The tick period must be a whole number of µs dividing the 64 MHz clock: 40, 50, 62.5 and 100 kHz
  are valid.

**Sampling** (`MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY`) is how often the motion profile is sampled
into windows. Inside a window, the step rate ramps linearly.

- A window costs ~0.58 ms: soft float on the M0+, about 10 times the MKS (F407). Pressure advance and
  input shaping add their own per-window work.
- Rest (minimum) speed = 2 × frequency / steps per mm: 3.1 mm/s at 125 Hz.
- The step queue covers `U_SEGMENT_QUEUE_SIZE` / frequency of steps: 128 ms at 125 Hz with 16 windows.

## Measurements

### Setup

- SKR Mini E3 V3 on an Ender-3, X and Y TMC2209 (UART). Build profile `release-opt`, features
  `skr_mini_e3_v3_fdm` (the profile of then, `SKR_FDM` above; it then included `motion-metrics`) +
  `with-pressure-advance` +
  `with-input-shaping`, `MACHINE_TYPE=CBR3DPrinter`, `SERIAL_PORT2_BAUD_RATE=250000`.
  `mcu-bench` was added to measure. Without `motion-metrics`, only the ticker cost and the job
  times were measured.
- Limits: 3000 mm/s², 40000 mm/s³, look-ahead of 40 moves. Test speeds were capped at 300 mm/s.
- Safety: `G28 X Y` after every flash (built with `HOMING_Z_RAISE_MM=0`, so Z never moved), then
  `G92 Z0`. Every move stayed inside X/Y 30-190 mm.
- Workloads, streamed over USB:
  - `long300`: 160 mm X moves and diagonals at 300 mm/s.
  - `poly055`: circle r = 30 mm of 0.55 mm chords at 116 mm/s.
  - `poly1`: circle r = 40 mm of 1 mm chords at 300 mm/s.
  - `poly02`: circle r = 20 mm of 0.2 mm chords at 100 mm/s.

### Method

- **Step ticker CPU**: `M801` (feature `mcu-bench`) times a tight integer loop with the executor
  blocked. Its slowdown with the ticker running (right after a move) against the ticker stopped
  (parked) is the exact interrupt load. On the M0+, `M801` blocks the executor for tens of
  milliseconds, so it was not run during motion: the step queue would run dry at speed.
- **Stalls, planner and stepper costs**: `M800` (feature `motion-metrics`) after each workload.
- **Profile tracking**: host tests (`printhor/src/bin/motion/step_timing_tests.rs`), replaying
  `task_stepper` tick by tick with 80 steps/mm and a 20 µs tick.

### Step ticker CPU (ticker running, machine idle)

| Interpolation | Production | With `motion-metrics` |
|---|---|---|
| 40 kHz | 21.6 % | 34.6-35.1 % |
| 50 kHz | 27.1 % | 43.1-43.8 % |

### Step timing resolution (80 steps/mm)

| Speed | Steps/s | Step period | 40 kHz | 50 kHz |
|---|---|---|---|---|
| 50 mm/s | 4000 | 250 µs | 10 % | 8 % |
| 100 mm/s | 8000 | 125 µs | 20 % | 16 % |
| 150 mm/s | 12000 | 83 µs | 30 % | 24 % |
| 200 mm/s | 16000 | 62 µs | 40 % | 32 % |
| 300 mm/s | 24000 | 42 µs | 60 % | 48 % |

### Profile tracking (sampling, host)

Error of the step train beyond the tick quantization, as a % of the step period. Rest-to-rest
moves, 80 steps/mm, 20 µs tick:

| Acceleration / jerk | 100 Hz | 125 Hz | 200 Hz | 250 Hz |
|---|---|---|---|---|
| 3000 mm/s² / 40000 mm/s³ (board defaults) | 1.2 % | 0.5 % | 0 | 0 |
| 1250 / 40000 (PrusaSlicer MK3 profile) | 21.2 % | 0.4 % | 0 | 0 |
| 800 / 40000 | 0.4 % | 0.8 % | 0 | 0 |

### Stepper task CPU on long moves (`long300`, ~0.75 s per move, with `motion-metrics`)

| Config | Interpolation time per move | Share of the move |
|---|---|---|
| 50 kHz / 100 Hz | 190 ms | 25 % |
| 50 kHz / 125 Hz | 240 ms | 32 % |
| 50 kHz / 200 Hz | 380 ms | 51 % |
| 50 kHz / 250 Hz | 481 ms | 64 % |
| 40 kHz / 100 Hz | 164 ms | 22 % |
| 40 kHz / 125 Hz | 204 ms | 27 % |

This includes the per-window work of pressure advance and input shaping, and the ticker preemption.

### Curves of short segments (`motion-metrics`): stalls (total time / episodes) and average speed

| Config | `poly055` | `poly1` | `poly02` |
|---|---|---|---|
| 50 kHz / 250 Hz / 10 | 3136 ms / 144, 42 mm/s | 4560 ms / 122, 60 mm/s | 602 ms / 195, 27 mm/s |
| 50 kHz / 200 Hz / 10 | 3803 ms / 34, 43 mm/s | 4026 ms / 42, 67 mm/s | 5201 ms / 50, 19 mm/s |
| 50 kHz / 100 Hz / 10 | 2693 ms / 21, 40 mm/s | 2866 ms / 23, 66 mm/s | 3057 ms / 47, 22 mm/s |
| 40 kHz / 100 Hz / 10 | 2127 ms / 20, 15 mm/s⁴ | 2243 ms / 22, 23 mm/s⁴ | 4167 ms / 47, 22 mm/s |
| 50 kHz / 125 Hz / 16 | 1790 ms / 21, 53 mm/s | 2144 ms / 18, 24 mm/s⁴ | 2560 ms / 35, 24 mm/s |
| **40 kHz / 125 Hz / 16** | **1620 ms / 16, 56 mm/s** | **1397 ms / 17, 76 mm/s** | **1298 ms / 39, 31 mm/s** |

⁴ Throughput slowdown lock-in (see [Open points](#open-points)).

In every config, the planner took 3.6-5.8 ms per move on average, and its chaining runs took up to
50-114 ms.

Without `motion-metrics` (job times, curves `poly055` / `poly1` / `poly02`):
- 40 kHz / 125 Hz / 16: 7.3 s / 30.9 s⁴ / 12.0 s.
- 50 kHz / 250 Hz / 10: 8.9 s / 10.1 s / 13.5 s.

## Reproduce

```shell
# Your build with the new defaults (SKR_FDM: the features of the profile of then, see above)
DEFMT_LOG=info MACHINE_TYPE=CBR3DPrinter SERIAL_PORT2_BAUD_RATE=250000 \
RUSTFLAGS='--cfg board="skr_mini_e3_v3"' \
cargo run --profile release-opt --no-default-features \
  --features $SKR_FDM,with-pressure-advance,with-input-shaping \
  --target thumbv6m-none-eabi --bin printhor

# Other frequencies: STEP_PLANNER_CLOCK_FREQUENCY, MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY and
# U_SEGMENT_QUEUE_SIZE are build-time variables (touch src/board_stm32g0/mod.rs first: cargo does
# not rebuild on a variable change). Add the mcu-bench feature for M801
```

`M800 S0` before a job and `M800` after it give the stall and planner metrics. `M801` with the
machine idle, parked (10 s after the last move) and right after a move, gives the ticker load.
