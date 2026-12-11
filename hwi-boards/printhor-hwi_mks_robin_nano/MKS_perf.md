# MKS Robin Nano V3.1 — step generation performance

Measured on the board (STM32F407VET6 at 168 MHz):

- [Step generation modes](#step-generation-modes-2026-12-09) (2026-12-09): the SysTick ticker and
  the step engine (timer, DMA and the `BSRR` encoder), each combination of them measured with the
  same moves: the CPU they take, how fast they go, their limits and `MAX_STEP_RATE`.
- [Recommendation](#recommendation) and the sections after it (2026-11-27): which interpolation and
  sampling frequencies give the SysTick ticker the best combination of **high speed** and **step
  signal quality**.

## Step generation modes (2026-12-09)

The board makes the steps in one of two ways, chosen at build time:

| | SysTick ticker (the default) | Step engine (`step-engine-dma`) |
|---|---|---|
| What writes the STEP pins | The CPU, in the SysTick interrupt: the DDA of every motor at each tick (`STEP_PLANNER_CLOCK_FREQUENCY`, 200 kHz) | TIM8 and DMA2, into the `BSRR` of the ports (the `BSRR` encoder): the CPU renders the DDA's ticks into a ring of 256 entries ahead of them, in TIM8_CC's interrupt (the highest priority) |
| When a step happens | On the tick grid (5 µs at 200 kHz), late by whatever holds the SysTick off (interrupts, critical sections) | When the DMA writes it: at its time within the tick (sub-tick, the default) or on the tick grid (before sub-tick), whatever the CPU is doing |
| Step mode | Edge only: a toggle per step (the TMC2209's `dedge`, which `with-trinamic` sets) | Pulsed (2 µs pulses, any driver) or edge (`STEP_PULSE_MODE`, needs `with-trinamic`) |
| CPU | Per tick while moving, whether a motor steps or not (stopped when idle) | Per ring entry: two per step in pulsed mode, and an interrupt per entry (the timers raise CCxIF at the overflow) |
| Ceiling | A step per tick and motor: 200 K steps/s per motor at 200 kHz (500 mm/s at 400 steps/mm) | The CPU: see below. `MAX_STEP_RATE` = 64000 caps every move |

The SKR Mini E3's other encoder (`TimerEncoder`: STEP on timer outputs) is not possible here: no
STEP pin of this board is on a TIM1/TIM8 output.

### Combinations measured

| | Step generation | Code in | Step times | Measured |
|---|---|---|---|---|
| A | SysTick ticker, 200 kHz | Flash | Tick grid | 2026-12-09 |
| B | SysTick ticker, 100 and 250 kHz | Flash | Tick grid | 2026-12-09 (50–250 kHz on 2026-11-27, firmware 0.0.5: [Step ticker CPU](#step-ticker-cpu)) |
| C | SysTick ticker, 200 kHz | RAM (`step-isr-in-ram`) | Tick grid | 2026-12-09 |
| D | Step engine, pulsed | Flash | Tick grid (8336dea, before sub-tick) | 2026-12-09 |
| E | Step engine, pulsed | RAM | Tick grid (8336dea) | 2026-12-09 |
| F | Step engine, pulsed (its default) | Flash | Sub-tick | 2026-12-09 |
| G | Step engine, pulsed | RAM | Sub-tick | 2026-12-09 |
| — | Step engine, edge | | | Not measured: it needs `with-trinamic`, and the bench runs without it. One entry per step instead of two: likely much cheaper |
| — | Step engine at other tick frequencies | | | Not measured |

**Method.**
- The same build for all: X/Y only, USB, `release-opt`.
  - No `motion-metrics`, which doubles the ticker's cost.
  - `MAX_STEP_RATE=0`, no cap, to find the ceilings.
- 400 steps/mm (50 full steps/mm × 8 micro-steps), free motors, no `with-trinamic`. The ticker only
  toggles, so the drivers took half of its steps, without `dedge`. That doesn't change the CPU.
- 300 mm moves at a given sum of steps per second of the motors, in three directions:
  - X alone;
  - X and Y with their steps apart (3-4-5);
  - X and Y together (45°).
- **CPU in use**:
  - The PC sampled through the debug probe (DWT_PCSR, ~2 kHz, the core not halted) from the `G1`
    to the `M400`'s `ok`. Idle is the executor's WFE loop.
  - It includes the planner and the stepper task, which do the same work in every mode.
  - Exception entry and exit (about 3 % at these interrupt rates) are not seen.
  - Repeats agree within 1–2 points.
- **Behind**: the move took longer than the ticker, which kept to the plan in every run. The
  engine's ring ran dry (underruns): every step was there, but the motors stopped and started.
  `×1.21` is the move's time over the planned time.

### CPU in use during the move (% of the core)

X alone:

| Steps/s (mm/s) | 32 K (80) | 64 K (160) | 100 K (250) | 200 K (500) |
|---|---|---|---|---|
| A ticker 200 kHz | 23 | 24 | 27 | 29 |
| B ticker 100 kHz | 13 | 16 | 17 | 18¹ |
| B ticker 250 kHz | 27 | 28 | 30 | 32 |
| C ticker 200 kHz, RAM | 30 | 33 | 35 | 40 |
| D engine, grid | 55 | 79 | 90, behind ×1.21 | 88, behind ×1.60 |
| E engine, grid, RAM | 64 | 88 | 92, behind ×1.30 | 91, behind ×1.71 |
| **F engine, sub-tick** | **50** | **72** | 87, behind ×1.12 | 86, behind ×1.58 |
| G engine, sub-tick, RAM | 60 | 83 | 91, behind ×1.24 | 91, behind ×1.74 |

X and Y, their steps apart (3-4-5: X 0.8, Y 0.6):

| Steps/s (mm/s) | 64 K (114) | 100 K (179) | 200 K (357) | 350 K (625) |
|---|---|---|---|---|
| A ticker 200 kHz | 27 | 29 | 33 | 37 |
| B ticker 100 kHz | 17 | 19 | 20¹ | 21¹ |
| B ticker 250 kHz | 32 | 32 | 37 | 39 |
| C ticker 200 kHz, RAM | 38 | 39 | 44 | 44 |
| D engine, grid | 82 | 94, behind ×1.15 | 92, behind ×1.52 | 89, behind ×1.62 |
| E engine, grid, RAM | 92 | 96, behind ×1.26 | 94, behind ×1.64 | 92, behind ×1.73 |
| **F engine, sub-tick** | **78** | 95, behind ×1.13 | 91, behind ×1.50 | 90, behind ×1.84 |
| G engine, sub-tick, RAM | 90 | 95, behind ×1.30 | 94, behind ×1.72 | 93, behind ×2.07 |

X and Y together (45°):

| Steps/s (mm/s) | 64 K (113) | 100 K (177) | 200 K (354) | 400 K (707) |
|---|---|---|---|---|
| A ticker 200 kHz | 27 | 27 | 30 | 33 |
| B ticker 100 kHz | 17 | 17 | 22¹ | 23¹ |
| B ticker 250 kHz | 31 | 33 | 35 | 36 |
| C ticker 200 kHz, RAM | 35 | 37 | 42 | 44 |
| D engine, grid | 56 | 69 | 86, behind ×1.18 | 84, behind ×1.43 |
| E engine, grid, RAM | 67 | 80 | 89, behind ×1.27 | 88, behind ×1.52 |
| **F engine, sub-tick** | **56** | **72** | 87, behind ×1.26 | 85, behind ×1.58 |
| G engine, sub-tick, RAM | 71 | 87 | 92, behind ×1.44 | 89, behind ×1.78 |

¹ At its limit: a step per tick, 100 K steps/s per motor (250 mm/s at 400 steps/mm). The planner
caps the move there, so it is not behind.

**Ceiling of F, the engine as built** (its own counters, `motion-metrics`, a few speeds between):
on plan up to 88 K steps/s with X alone (87 % of the CPU), 80 K with two motors apart (86 %), and
96 K and more with two together (74 % at 96 K).

**The host during a move** (`M114` every 0.25 s, X and Y at 500 mm/s: 400 K steps/s):

- ticker: answered within 1 ms;
- engine without a cap: no answer until the move ended, 4.7 s, its interrupt taking everything;
- engine with `MAX_STEP_RATE` = 64000: answered within 1–3 ms (the move at 113 mm/s).

**Size** (the same features; flash: `.text` + `.rodata` + `.data`, RAM: `.data` + `.bss`):

| | Flash | RAM |
|---|---|---|
| A ticker | 160.5 KB | 21.3 KB |
| C ticker, RAM | 160.7 KB | 22.7 KB |
| D engine, grid | 166.8 KB | 28.5 KB |
| E engine, grid, RAM | 167.1 KB | 32.7 KB |
| F engine, sub-tick | 167.6 KB | 29.5 KB |
| G engine, sub-tick, RAM | 167.9 KB | 34.5 KB |

The engine's ring takes 6 KB of RAM (256 entries × 24 B) and its end times 1 KB more.

### What they say

- **The SysTick ticker is the cheapest on this MCU.**
  - It takes 23–37 % of the CPU at 200 kHz whatever the rate, about a quarter of it at the slowest
    move: its cost is per tick.
  - It has no ceiling below its tick: X at 500 mm/s and X and Y at 707 mm/s on plan, and the host
    answered at once.
  - Its steps are on the tick grid: a jitter of one tick, 32 % of the step period at 64 K steps/s
    (see [Step timing resolution](#step-timing-resolution)), and late by whatever holds the
    interrupt off.
  - It needs drivers that step on both edges (`with-trinamic`).
- **The step engine costs 2–3 times more at the same rate** (72 % against 24 % with X alone at
  64 K steps/s) and the CPU bounds it.
  - Beyond its ceiling the ring runs dry (the moves 1.1–2 times slower) and its interrupt, at the
    highest priority, leaves nothing to the host.
  - `MAX_STEP_RATE` = 64000 keeps it on plan, at 78 % of the CPU at most.
  - What it buys:
    - every step at its exact time (sub-tick, < 100 ns rms off on the logic analyzer);
    - steps immune to the CPU's latency;
    - pulsed steps for any driver.
  - Its cost is the rendering: two ring entries per step in pulsed mode, and an interrupt per
    entry. Edge mode, unmeasured, would halve the entries.
- **Sub-tick against the tick grid:**
  - cheaper with one motor (72 % against 79 % at 64 K with X alone) and with the steps of two
    apart;
  - 1–3 points dearer with two motors stepping in the same tick (45°, below the ceiling).
- **Code in RAM is slower in both modes on the F407:** 7–10 points more for the ticker, 10–15 for
  the engine. Flash runs through the ART accelerator (the instruction cache and prefetch), while
  fetches from RAM compete with the data on the bus. Keep it in flash on this board. The SKR Mini
  E3's G0 is the other way around (`motion-in-ram`).

## Recommendation

| Profile | Interpolation `STEP_PLANNER_CLOCK_FREQUENCY` | Sampling `MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY` | Max feed rate¹ | Step timing jitter² at 300 / 600 mm/s | Step ticker CPU³ idle / at 600 mm/s |
|---|---|---|---|---|---|
| **High speed + quality (default)** | **200 kHz** | **500 Hz** | 2000 mm/s | 15 % / 30 % | 24 % / 29 % |
| Low CPU | 100 kHz | 500 Hz | 1000 mm/s | 30 % / 60 % | 12 % / 17 % |
| Maximum | 250 kHz | 500 Hz | 2500 mm/s | 12 % / 24 % | 31 % / 35 % |

¹ One step per tick and motor, at the default 100 steps/mm (50 units/mm × 2 micro-steps).
² Peak-to-peak variation of the step interval, relative to the step period (see [Step timing resolution](#step-timing-resolution)).
³ Production build (without `motion-metrics`), measured as described in [Method](#method), on
firmware 0.0.5 at 100 steps/mm. The ticker of today stops when idle (0 %) and takes 23–37 % while
moving at 200 kHz (see [Step generation modes](#step-generation-modes-2026-12-09)).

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

The combinations of [Step generation modes](#step-generation-modes-2026-12-09) come from one X/Y
build:

- the engine: `step-engine-dma`;
- the code in RAM: `step-isr-in-ram`;
- the ticker's frequency: `STEP_PLANNER_CLOCK_FREQUENCY`;
- no cap: `MAX_STEP_RATE=0`; the engine's own counters: `motion-metrics`, `M800`.

The X/Y build's features:

```shell
FEATURES=mks_robin_nano_v3_1,with-ps-on-default-on,with-motion,with-motion-stepper,with-motion-chaining,\
with-x-axis,with-y-axis,with-arcs,with-beziers,with-serial-usb,with-serial-port-2,with-print-job,\
sd-card-uses-spi,with-spi,with-motion-cartessian-kinematics,float-point-f32-impl
touch hwi-boards/printhor-hwi_mks_robin_nano/src/board_stm32f4/mod.rs printhor-hwa-common/src/contract.rs
MAX_STEP_RATE=0 cargo build --profile release-opt --no-default-features \
  --features $FEATURES,step-engine-dma --target thumbv7em-none-eabihf --bin printhor
```

The CPU in use is sampled through the debug probe without halting the core:

1. Set `DEMCR.TRCENA` (`0xE000EDFC`, bit 24) and `DWT_CTRL.CYCCNTENA` (`0xE0001000`, bit 0).
2. Read `DWT_PCSR` (`0xE000101C`) in a loop while the move runs.
3. Map the samples to the ELF's symbols. Idle is `embassy_executor::...::Executor::run`.
