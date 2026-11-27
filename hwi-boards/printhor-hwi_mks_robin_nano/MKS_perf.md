# MKS Robin Nano V3.1 — step generation performance

Which interpolation and sampling frequencies give this board the best combination of **high speed**
and **step signal quality**, measured on the board (STM32F407VET6 at 168 MHz) on 2026-11-27.

## Recommendation

| Profile | Interpolation `STEP_PLANNER_CLOCK_FREQUENCY` | Sampling `MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY` | Max feed rate¹ | Step timing jitter² at 300 / 600 mm/s | Step ticker CPU³ idle / at 600 mm/s |
|---|---|---|---|---|---|
| **High speed + quality (default)** | **200 kHz** | **500 Hz** | 2000 mm/s | 15 % / 30 % | 24 % / 29 % |
| Low CPU | 100 kHz | 500 Hz | 1000 mm/s | 30 % / 60 % | 12 % / 17 % |
| Maximum | 250 kHz | 500 Hz | 2500 mm/s | 12 % / 24 % | 31 % / 35 % |

¹ One step per tick and motor, at the default 100 steps/mm (50 units/mm × 2 micro-steps).
² Peak-to-peak variation of the step interval, relative to the step period (see [Step timing resolution](#step-timing-resolution)).
³ Production build (without `motion-metrics`), measured as described in [Method](#method).

**200 kHz / 500 Hz is the optimum for high speed and step quality, and the default of the board**:

- 500 Hz sampling: the steps follow the S-curve profile within the tick quantization for every
  acceleration and jerk tested, up to 500000 mm/s³. At 100 Hz, the first steps of a move were off
  by up to 39 % of a step period with a typical FDM profile (1250 mm/s², 40000 mm/s³), and by
  191 % with 500000 mm/s³.
- 200 kHz interpolation: it halves the step timing quantization of 100 kHz, and doubles the
  maximum feed rate. The step ticker then takes 24-29 % of the CPU. Under load (short segments at
  up to 190 mm/s and 600 mm/s moves), it showed no ticker stall, no starvation and no slowdown.
- 250 kHz only pays off above ~600 mm/s. Compared with 200 kHz it cuts the jitter by another
  20 %, but adds 7 points of CPU and slows the planner and the stepper task down more (planner
  runs of up to 0.85 ms).

Avoid these settings:
- Below 100 kHz: 50 kHz caps the feed rate at 500 mm/s, below the default maximum speed of 600 mm/s.
- Above 250 kHz: CPU.
- 100 Hz sampling: profile errors at the start of moves.
- Above 500 Hz sampling: the rest (minimum) speed rises to 20 mm/s at 1000 Hz, and the step queue
  only covers 4 ms.

The other profiles are build-time overrides. The frequencies are `const_env` items, and cargo does
not rebuild when an environment variable changes, so touch the board module (or run `cargo clean
-p printhor-hwi_mks_robin_nano`) first:

```shell
touch hwi-boards/printhor-hwi_mks_robin_nano/src/board_stm32f4/mod.rs
STEP_PLANNER_CLOCK_FREQUENCY=100000 MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY=500 \
DEFMT_LOG=info RUSTFLAGS='--cfg board="mks_robin_nano"' \
cargo run --profile release-opt --no-default-features --features mks_robin_nano_base \
  --target thumbv7em-none-eabihf --bin printhor
```

With the defaults, the boot log shows `SYST reload set to 839 (200000 Hz)` and `Segment sampling: 500 Hz
(2000 us period). Micro-segment interpolation: 200000 Hz (5 us period)`.

## What each frequency controls

**Interpolation** (`STEP_PLANNER_CLOCK_FREQUENCY`) is the rate of the step ticker (SysTick
interrupt). On each tick the second-order DDA of every axis decides whether a step is due. Steps
are pin toggles: the TMC2209 steps on both edges (`dedge`).

- Max feed rate = frequency / steps per mm, because there is at most one step per tick and motor.
- Every step lands on the tick grid, so consecutive step intervals differ by one tick. The relative
  jitter is steps per second / frequency. The TMC2209 interpolation (MicroPlyer, on for every axis)
  smooths the motor current, but it follows the step period it measures, so the jitter still turns
  into velocity ripple.
- The cost is ~1.2 µs per tick, linear in the frequency. It also slows every other task down: the
  planner and the stepper task run ~2× longer at 250 kHz than at 50 kHz.
- The tick period must be a whole number of µs and divide the 168 MHz clock: 50, 100, 125, 200 and
  250 kHz are valid.

**Sampling** (`MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY`) is how often the motion profile is sampled
into windows. Inside a window, the step rate of each axis ramps linearly between the profile speeds
at the window ends.

- Profile tracking: the start of an S-curve (v ∝ t²) is approximated by straight lines, one per
  window. Shorter windows track it better.
- Cost: ~53 µs per window, so the cost is proportional to the frequency on long moves. A segment
  shorter than a window is a single window, so short segments cost the same up to ~250 Hz.
- Rest (minimum) speed = 2 × frequency / steps per mm. It is the speed every move starts and stops
  at, and the slowest speed a move can be programmed at: 10 mm/s at 500 Hz and 100 steps/mm.
- Step queue = `U_SEGMENT_QUEUE_SIZE` (4) / frequency: 8 ms at 500 Hz. It must cover the longest
  time the stepper task can be held off. The longest measured was a 0.85 ms planner run.

## Measurements

### Setup

- MKS Robin Nano V3.1, X and Y TMC2209 drivers in UART mode with free motors. Build profile
  `release-opt`, features `mks_robin_nano` (X/Y only), firmware 0.0.5 (commit 6cda5ca plus the
  changes of the same day).
- Motion limits: 600 mm/s, 9800 mm/s², 19600 mm/s³ (raised to 500000 mm/s³ with `M800 J` for the
  short segment workloads, so that they are not limited by the 10-move look-ahead).
- Workloads, streamed over USB:
  - `long600`: 150 mm X and diagonal moves at 600 mm/s.
  - `poly055`: circle r = 30 mm of 0.55 mm chords at 115 mm/s.
  - `poly1`: circle r = 40 mm of 1 mm chords at 190 mm/s.
  - `poly02`: circle r = 20 mm of 0.2 mm chords at 82 mm/s.

### Method

- **Step ticker CPU**: `M801` (feature `mcu-bench`) times a tight integer loop with the executor
  blocked, so only interrupts can slow it down. Its slowdown against the parked state (ticker
  stopped) is the exact interrupt load. It was measured with the ticker running idle (right after
  a move) and while cruising at 600 mm/s. `M800`'s own ISR load figure underestimates it about 2×,
  because it misses the exception entry/exit and the cache pollution.
- **Stalls, starvation, planner and stepper costs**: `M800` (feature `motion-metrics`) after each
  workload.
- **Profile tracking**: host tests (`printhor/src/bin/motion/step_timing_tests.rs`). They replay
  `task_stepper` tick by tick in the firmware arithmetic and compare every step with the time the
  exact position crosses its half step.

### Step ticker CPU

| Interpolation | Production: idle / 600 mm/s | With `motion-metrics`: idle / 600 mm/s |
|---|---|---|
| 50 kHz | — | 10.6 % / 14.5 % |
| 100 kHz | 11.9 % / 16.9 % | 21.3 % / 25.3 % |
| 125 kHz | 15.7 % / 20.3 % | 27.2 % / 30.6 % |
| 200 kHz | 24.4 % / 28.9 % | 43.3 % / 46.8 % |
| 250 kHz | 31.4 % / 35.2 % | 54.3 % / 57.2 % |

The ticker cost does not depend on the sampling frequency (identical at 100, 200, 250, 500 and
1000 Hz). `motion-metrics` doubles it (two time reads per tick): enable it only to diagnose.

### Step timing resolution

The jitter of the step interval (one tick) relative to the step period, at 100 steps/mm:

| Speed | Steps/s | Step period | 100 kHz | 125 kHz | 200 kHz | 250 kHz |
|---|---|---|---|---|---|---|
| 50 mm/s | 5000 | 200 µs | 5 % | 4 % | 2 % | 2 % |
| 100 mm/s | 10000 | 100 µs | 10 % | 8 % | 5 % | 4 % |
| 200 mm/s | 20000 | 50 µs | 20 % | 16 % | 10 % | 8 % |
| 300 mm/s | 30000 | 33 µs | 30 % | 24 % | 15 % | 12 % |
| 600 mm/s | 60000 | 17 µs | 60 % | 48 % | 30 % | 24 % |
| 1000 mm/s | 100000 | 10 µs | 100 % | 80 % | 50 % | 40 % |

### Profile tracking (sampling)

Error of the step train beyond the tick quantization, as a % of the step period. Rest-to-rest
moves along (0.6, 0.8), 100 steps/mm, 100 kHz ticker. The error appears at the slow start and end
of the moves:

| Acceleration / jerk | 100 Hz | 200 Hz | 250 Hz | 500 Hz | 1000 Hz |
|---|---|---|---|---|---|
| 3000 mm/s² / 50000 mm/s³ | 3.7 % | 0 | 0 | 0 | 0 |
| 9800 / 19600 (board defaults) | 1.1 % | 0 | 0 | 0 | 0 |
| 1250 / 40000 (FDM slicer profile) | 38.7 % | 0 | 0 | 0 | 0 |
| 9800 / 500000 | 191 % | 53 % | 1.7 % | 0 | 0 |

### Sampling cost and limits (100 kHz ticker)

| Sampling | Window cost | Stepper CPU on long moves⁴ | Step queue (4 windows) | Rest speed (100 steps/mm) |
|---|---|---|---|---|
| 100 Hz | 54 µs | 0.7 % | 40 ms | 2 mm/s |
| 200 Hz | 53 µs | 1.4 % | 20 ms | 4 mm/s |
| 250 Hz | 53 µs | 1.8 % | 16 ms | 5 mm/s |
| 500 Hz | 53 µs | 3.5 % | 8 ms | 10 mm/s |
| 1000 Hz | 52 µs | 6.7 % | 4 ms | 20 mm/s |

⁴ Measured with `motion-metrics` (`long600`, ~0.75 s per move), the ticker preemption included.

No ticker stall, starvation or slowdown was caused by the firmware at any of these points. The only
stall is the start of the first move after `M800 S0`. Moves of short segments run at their
programmed speed (0.2 mm chords at ~80 mm/s, ~400 segments/s).

### High interpolation with 500 Hz sampling, under load (`motion-metrics`)

| | 200 kHz / 500 Hz | 250 kHz / 500 Hz |
|---|---|---|
| Ticker stalls during motion | none | none |
| Starved gaps / slowdowns | 0 / 0 | 0 / 0 |
| Planner run (avg / max) | 131-153 / 681 µs | 163-190 / 852 µs |
| Look-ahead chaining (avg / max) | 93-114 / 646 µs | 117-143 / 803 µs |
| Stepper task per short segment | 131-389 µs | 160-481 µs |
| Workload times | as at 100 kHz | as at 100 kHz |

The longest planner run (0.85 ms) stays well inside the 8 ms step queue.

## Interactions and limits

- **Micro-stepping**: the step rates, and with them the max feed rate and the jitter, scale with
  the steps per mm. With 16 micro-steps (800 steps/mm) 100 kHz caps the feed rate at 125 mm/s and
  250 kHz at 312 mm/s. For high speed, keep few native micro-steps and let the TMC2209 interpolate
  to 256: interpolation is on for every axis by default (`TMC_INTERPOLATE_ALL_AXES`).
- **Slow moves**: no move runs slower than the rest speed (10 mm/s at 500 Hz). If slower moves are
  needed (CNC, engraving), use 250 Hz (5 mm/s), which is still clean up to 50000 mm/s³.
- **Other features** (Z and E axes, input shaping, pressure advance, heaters) were not enabled in
  these measurements. They add work per window and per tick, so re-check the headroom with `M800`
  and `M801` when they are.
- **USB after a debugger reset**: after `probe-rs download` + reset, USB may not enumerate (the
  firmware runs). A cold power-up or `probe-rs run` boots normally.

## Fixed during the benchmark (they affect speed and quality on this board)

- **Flash ART accelerator** (instruction/data caches and prefetch) enabled at boot. embassy only set
  the flash latency, so the core stalled on every flash fetch. Everything runs 1.5-2× faster (a
  motion profile: 48 → 31 µs, a window: 78 → 54 µs).
- **TMC2209 UART**: Y on PD7 (was PD1), and 9600 baud (was 1200, below the TMC2209 auto-baud range).
  At 19200, the bit-banged UART misread replies every few seconds.
- **Step train jumps of a whole step period** on segmented paths, seen with a logic analyzer. A
  segment end on a half step (one in ten with 3-decimal G-code at 100 steps/mm) was redirected by a
  whole step through `f32` rounding. Fixed by `motion::split_start_deviation`, with regression tests
  in `step_timing_tests.rs`.
- **TMC health check during jobs**: it ran in the short gaps of a streamed job, held the motion
  driver and garbled the replies (moves slowed down to ~25 mm/s, or the job hung). Drivers are now
  checked only after `TMC_CHECK_IDLE_MS` (2 s) of continuous idleness.

## Reproduce

```shell
# On the board: M800 (motion metrics) and M801 (micro-benchmarks)
DEFMT_LOG=info RUSTFLAGS='--cfg board="mks_robin_nano"' \
cargo run --profile release-opt --no-default-features \
  --features mks_robin_nano_base,motion-metrics,mcu-bench --target thumbv7em-none-eabihf --bin printhor

# On the host: step timing regularity and profile tracking
cargo test --profile dev --no-default-features --features native,cartessian-fdm,with-motion-chaining \
  --bin printhor step_timing
```

`M801` with the machine idle, then again while a long move is running (for example `G1 X2000
F36000`), gives the ticker load. `M800 S0` before a job and `M800` after it give its metrics.
