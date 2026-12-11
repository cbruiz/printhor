# SKR Pico V1.0 — step generation performance

Which interpolation and sampling frequencies give this board the best combination of **speed** and
**step signal quality**. Measured on 2026-11-27 on the board (RP2040: Cortex-M0+ at 133 MHz, no
FPU, soft float through the ROM routines), bare (USB only: no motors, no motor power).

Measured with a single core. Since 2026-11-28 the profiles run the motion on core 1
(`with-motion-core`, see "Dual core" in the [README](README.md)): to reproduce these numbers, comment
it out in the `skr_pico_v1_base` profile. The frequencies have not been re-optimized for the dual core.

## Recommendation

| Profile | Interpolation `STEP_PLANNER_CLOCK_FREQUENCY` | Sampling `MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY` | Step queue `U_SEGMENT_QUEUE_SIZE` | Max feed rate¹ | Step timing jitter² at 150 / 300 mm/s | Step ticker CPU³ idle / at 300 mm/s | Curve job time⁴ |
|---|---|---|---|---|---|---|---|
| **Fluid motion (default)** | **50 kHz** | **200 Hz** | **24** (120 ms) | 625 mm/s | 24 % / 48 % | 11.2 % / 16.1 % | 100 % |
| High jerk / CNC | 50 kHz | 250 Hz | 30 (120 ms) | 625 mm/s | 24 % / 48 % | 11.2 % / 16.1 % | 99 % (109 % with input shaping⁵) |
| Finer step timing | 100 kHz | 200 Hz | 24 (120 ms) | 1250 mm/s | 12 % / 24 % | 22.0 % / 28.6 % | 115 % |
| Low CPU | 40 kHz | 200 Hz | 24 (120 ms) | 500 mm/s | 30 % / 60 % | 8.8 % / 12.9 % | 101 % |

¹ One step per tick and motor, at the default 80 steps/mm (5 units/mm × 16 micro-steps).
² Peak-to-peak variation of the step interval (one tick), relative to the step period.
³ Production build (without `motion-metrics`), measured as described in [Method](#method).
⁴ `poly02` (circle of 0.2 mm chords at 100 mm/s, the most demanding workload), production build,
relative to the default.
⁵ With `motion-metrics`, against 200 Hz with input shaping.

**50 kHz / 200 Hz with 24 windows of step queue is the optimum for this board, and its default**. On
this M0+ without FPU, the limit on dense curves is the work per move (parsing, planning, look-ahead
chaining: ~5.5 ms per move), not the frequencies. Every tick and every window takes CPU from that
work, so the default spends the least CPU that keeps the step train faithful:

- **200 Hz sampling**: the steps follow the S-curve within the tick quantization for every usual
  profile, the FDM slicer one included (1250 mm/s², 40000 mm/s³) and up to 100000 mm/s³. At 100 Hz
  they were off by 21 % of a step period with the slicer profile. Above 200 Hz, nothing is gained for
  the usual profiles, and the cost shows with input shaping (6-8 % slower curves at 250 Hz) and from
  400 Hz (500 Hz: 11 % slower).
- **50 kHz interpolation**: the knee of the throughput. 40 kHz runs the curves no faster (1 %
  slower), with 25 % coarser steps and a 500 mm/s cap. From 62.5 kHz the extra ticks slow the curves
  down: +6 % at 62.5 kHz, +15 % at 100 kHz, +33 % at 125 kHz, ×1.9 at 200 kHz and ×3.1 at 250 kHz.
  625 mm/s is twice the default max speed (300 mm/s), and a Core-XY motor at 300 mm/s diagonals
  (~424 mm/s) stays below it.
- **24 windows (120 ms)**: they cover the longest planner run measured (31 ms) four times. The
  RAM is plentiful (264 KB).

No ticker stall happened in any configuration: the only stall of each workload (5-9 ms) is the start
of its first move after `M800 S0`. Compared with the SKR Mini E3 (same M0+ core at 64 MHz), the
same curves run 1.3-2 times faster and without the 16-39 stalls per curve measured there.

The other profiles:

- **High jerk / CNC** (250 Hz): within 1.25 % of a step period even at 500000 mm/s³ (200 Hz: 1.7 %
  at the 50 kHz tick). No measurable cost in the production build, but 6-8 % slower curves with input
  shaping (9 % on `poly02`), and a rest speed of 6.25 mm/s (5 at 200 Hz).
- **Finer step timing** (100 kHz): halves the step jitter (the TMC2209 interpolation smooths it
  anyway) at the cost of 11-13 points of CPU and 6-15 % slower curves.
- **Low CPU** (40 kHz): frees 2.4-3.2 points of CPU that the curves do not use.

Avoid these settings:

- Interpolation at 125 kHz or more: the curves slow down by a third (125 kHz) up to three times
  (250 kHz, 55-66 % of the CPU in the ticker).
- Sampling at 125 Hz or less: the S-curve starts are off by up to 21 % of a step period at 100 Hz
  with the slicer profile (0.4-2.9 % at 125 Hz with the usual profiles).
- Sampling at 500 Hz: 11 % slower curves, and rest speeds of 12.5 mm/s (X/Y) and 10.8 mm/s (E).
- `motion-metrics` in printing builds: it adds ~1.2 µs per tick (+6 points at 50 kHz). Enable it
  only to diagnose (`M800`).

The other profiles are build-time overrides. The frequencies and the queue size are `const_env`
items, and cargo does not rebuild when an environment variable changes, so touch the board module
(or run `cargo clean -p printhor-hwi_rp_2040`) first:

```shell
touch hwi-boards/printhor-hwi_rp_2040/src/board_skr_pico/mod.rs
STEP_PLANNER_CLOCK_FREQUENCY=100000 MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY=200 U_SEGMENT_QUEUE_SIZE=24 \
RUSTFLAGS='--cfg board="skr_pico_v1"' \
cargo run --profile release-opt --no-default-features --features skr_pico_v1_fdm \
  --target thumbv6m-none-eabi --bin printhor --target-dir target/skr_pico
```

## What each frequency controls

**Interpolation** (`STEP_PLANNER_CLOCK_FREQUENCY`) is the rate of the step ticker (the SysTick of
core 0 on a single core, the wrap interrupt of a PWM slice on core 1 with the dual core; at the
highest priority). On each tick the second-order DDA of every axis decides whether a
step is due. Steps are pin toggles: the TMC2209 steps on both edges (`dedge`).

- Max feed rate = frequency / steps per mm, because there is at most one step per tick and motor.
- Every step lands on the tick grid, so the step interval jitters by one tick. The relative jitter
  is steps per second / frequency.
- The cost is ~2.2 µs per tick with the machine idle, the same at every frequency (40-250 kHz), plus
  the stepping work while the motors run (+4-6 points at 300 mm/s). `motion-metrics` raises it to
  ~3.4 µs per tick.
- The tick period must be a whole number of µs (the firmware works in µs ticks) and divide the
  133 MHz clock: 40, 50, 62.5, 100, 125, 200 and 250 kHz are valid.

**Sampling** (`MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY`) is how often the motion profile is sampled
into windows. Inside a window, the step rate of each axis ramps linearly between the profile speeds
at the window ends.

- Profile tracking: the start of an S-curve (v ∝ t²) is approximated by straight lines, one per
  window. Shorter windows track it better.
- Cost: ~0.28 ms per window (ROM soft float), ~5 times the MKS (F407 with FPU) and half the SKR Mini
  E3. The stepper task takes ~9 % of the CPU on long moves at 200 Hz, ~16 % with input shaping.
- Rest (minimum) speed = 2 × frequency / steps per mm: 5 mm/s for X/Y at 200 Hz (80 steps/mm), 1 mm/s
  for Z (400 steps/mm) and 4.3 mm/s for E (93 steps/mm).
- Step queue = `U_SEGMENT_QUEUE_SIZE` / frequency: 120 ms with 24 windows at 200 Hz. It must cover the
  longest time the stepper task can be held off.

## Measurements

### Setup

- SKR Pico V1.0 (RP2040 B2, 2 MB flash), bare: USB only, no motors and no motor power. The step,
  direction and enable pins toggle as on a machine, so the CPU costs are the same; the drivers do not
  answer. Firmware 0.0.5 (commit 5329df5), build profile `release-opt`, features `skr_pico_v1_fdm`
  (X, Y, Z, E, heaters and fans tasks, Trinamic, probe, settings) + `mcu-bench` + `debug-skip-homing`,
  and `motion-metrics` for the `M800` runs. `TMC_INIT_VERIFY=false`, so that the configuration of the
  unpowered drivers (write only) does not hold the motion.
- Motion limits: the board defaults (300 mm/s, 3000 mm/s², 40000 mm/s³, look-ahead of 40 moves).
- The step queue was sized to 120 ms in every configuration (sampling × 0.12 s), to compare the
  frequencies alone.
- Workloads, streamed over USB one line per `ok` (as a host does; the link takes 0.26 ms per line):
  - `long300`: 160 mm X moves and 226 mm diagonals at 300 mm/s.
  - `poly055`: circle r = 30 mm of 0.55 mm chords at 116 mm/s (after a 136 mm move at 100 mm/s).
  - `poly1`: circle r = 40 mm of 1 mm chords at 300 mm/s.
  - `poly02`: circle r = 20 mm of 0.2 mm chords at 100 mm/s.

### Method

- **Step ticker CPU**: `M801` (feature `mcu-bench`) times a tight integer loop with the executor
  blocked, so only interrupts can slow it down. Its slowdown against the parked state (ticker stopped,
  before the first move) is the exact interrupt load. It was measured with the ticker running idle
  (right after a move: it parks 10 s later) and while cruising at 300 mm/s on X (24000 steps/s).
  `M800`'s own ISR load figure underestimates it 1.2-1.5× here (it misses the exception entry/exit).
- **Job times**: host wall time of each workload, first line to the `ok` of `M400`, production
  builds.
- **Stalls, starvation, planner and stepper costs**: `M800` (feature `motion-metrics`) after each
  workload.
- **Profile tracking**: host replay of `task_stepper` tick by tick in the firmware arithmetic
  (`printhor/src/bin/motion/step_timing_tests.rs`, `rest_to_rest_jumps_with`) with this board's
  80 steps/mm and ticks of 25, 20, 10 and 8 µs.
- Each configuration was a separate build (the board module touched, the board crate rebuilt), flashed
  over USB with `flash-picotool.sh` and measured unattended. The default and the 250 Hz configuration
  were measured twice: the production job times repeated within 1 %, the `motion-metrics` speeds
  within 2-4 % (one `poly1` run: 13 %).

### Step ticker CPU

| Interpolation | Production: idle / 300 mm/s | With `motion-metrics`: idle / 300 mm/s | Per tick (idle, production) |
|---|---|---|---|
| 40 kHz | 8.8 % / 12.9 % | — | 2.2 µs |
| 50 kHz | 11.2 % / 15.6-16.1 % | 17.2 % / 20.6-21.5 % | 2.2 µs |
| 62.5 kHz | 13.5 % / 19.2 % | 21.5 % / 25.8 % | 2.2 µs |
| 100 kHz | 22.0 % / 28.6 % | 34.5 % / 39.5 % | 2.2 µs |
| 125 kHz | 27.4 % / 34.8 % | — | 2.2 µs |
| 200 kHz | 43.8 % / 53.8 % | — | 2.2 µs |
| 250 kHz | 54.7 % / 66.2 % | — | 2.2 µs |

The ticker cost does not depend on the sampling frequency (11.2 % at 125, 200, 250, 400 and 500 Hz
with 50 kHz). With input shaping enabled, the idle ticker takes 2 more points (19.2 % with metrics).

### Step timing resolution (80 steps/mm)

| Speed | Steps/s | Step period | 40 kHz | 50 kHz | 62.5 kHz | 100 kHz | 125 kHz | 200 kHz |
|---|---|---|---|---|---|---|---|---|
| 50 mm/s | 4000 | 250 µs | 10 % | 8 % | 6 % | 4 % | 3 % | 2 % |
| 100 mm/s | 8000 | 125 µs | 20 % | 16 % | 13 % | 8 % | 6 % | 4 % |
| 150 mm/s | 12000 | 83 µs | 30 % | 24 % | 19 % | 12 % | 10 % | 6 % |
| 200 mm/s | 16000 | 62 µs | 40 % | 32 % | 26 % | 16 % | 13 % | 8 % |
| 300 mm/s | 24000 | 42 µs | 60 % | 48 % | 38 % | 24 % | 19 % | 12 % |
| 500 mm/s | 40000 | 25 µs | 100 % | 80 % | 64 % | 40 % | 32 % | 20 % |

### Profile tracking (sampling, host)

Error of the step train beyond the tick quantization, as a % of the step period. Rest-to-rest moves
along (0.6, 0.8), 80 steps/mm, 20 µs tick (50 kHz):

| Acceleration / jerk | 100 Hz | 125 Hz | 200 Hz | 250 Hz | 400 Hz | 500 Hz |
|---|---|---|---|---|---|---|
| 3000 mm/s² / 40000 mm/s³ (board defaults) | 1.2 % | 0.5 % | 0 | 0 | 0 | 0 |
| 1250 / 40000 (FDM slicer profile) | 21.2 % | 0.4 % | 0 | 0 | 0 | 0 |
| 800 / 40000 | 0.4 % | 0.8 % | 0 | 0 | 0 | 0 |
| 3000 / 100000 | 7.2 % | 2.9 % | 0 | 0 | 0 | 0 |
| 9800 / 500000 | 160 % | 98 % | 1.7 % | 0 | 0 | 0 |

The tick matters little, except at 500000 mm/s³: with a 10 or 8 µs tick (100 / 125 kHz) 200 Hz is
off by 52 % there, and 250 Hz by 1.2 %; with a 25 µs tick (40 kHz), 200 Hz by 0.7 %.

### Sampling cost and limits (50 kHz)

| Sampling | Window cost⁵ | Stepper CPU on long moves⁶ | Step queue | Rest speed X/Y · Z · E |
|---|---|---|---|---|
| 125 Hz | 287 µs | 5.4 % | 15 windows: 120 ms | 3.1 · 0.6 · 2.7 mm/s |
| 200 Hz | 285 µs | 8.6-9.0 % (16 % with input shaping) | 24: 120 ms | 5 · 1 · 4.3 mm/s |
| 250 Hz | 274 µs | 11.7-11.9 % (20 % with input shaping) | 30: 120 ms | 6.25 · 1.25 · 5.4 mm/s |
| 400 Hz | 275 µs | — | 48: 120 ms | 10 · 2 · 8.6 mm/s |
| 500 Hz | 283 µs | 21 % | 60: 120 ms | 12.5 · 2.5 · 10.8 mm/s |

⁵ `M801` (sample + interpolation of a window), production build, ticker idle. It grows with the
interpolation frequency (the ticker preempts it): 313-325 µs at 100 kHz, 340 µs at 125 kHz, 443 µs at
200 kHz and 558 µs at 250 kHz.
⁶ Interpolation time per move of `long300` (~0.83 s per move), with `motion-metrics`, the ticker
preemption included.

### Job times (production)

Host wall time per workload, in seconds, and relative to the default (average of its two runs):

| Config | `long300` | `poly055`⁷ | `poly1` | `poly02` |
|---|---|---|---|---|
| 40 kHz / 200 Hz | 13.62 | 3.24 (100 %) | 1.75 (100 %) | 3.47 (101 %) |
| 50 kHz / 125 Hz | 13.65 | 3.26 (100 %) | 1.75 (100 %) | 3.52 (103 %) |
| **50 kHz / 200 Hz** | 13.62 | 3.25 | 1.75 | 3.43 |
| 50 kHz / 250 Hz | 13.60 | 3.24 (100 %) | 1.75 (100 %) | 3.41 (99 %) |
| 50 kHz / 400 Hz | 13.53 | 3.35 (103 %) | 1.74 (99 %) | 3.58 (104 %) |
| 50 kHz / 500 Hz | 13.49 | 3.49 (107 %) | 1.80 (103 %) | 3.80 (111 %) |
| 62.5 kHz / 200 Hz | 13.64 | 3.25 (100 %) | 1.76 (101 %) | 3.62 (106 %) |
| 100 kHz / 200 Hz | 13.62 | 3.48 (107 %) | 1.86 (106 %) | 3.93 (115 %) |
| 100 kHz / 250 Hz | 13.60 | 3.65 (112 %) | 1.98 (113 %) | 4.10 (120 %) |
| 100 kHz / 500 Hz | 13.50 | 3.90 (120 %) | 2.20 (126 %) | 4.53 (132 %) |
| 125 kHz / 250 Hz | 13.62 | 3.86 (119 %) | 2.16 (123 %) | 4.55 (133 %) |
| 200 kHz / 250 Hz | 13.64 | 5.10 (157 %) | 3.10 (177 %) | 6.59 (192 %) |
| 250 kHz / 250 Hz | 13.66 | 8.18 (252 %) | 4.55 (260 %) | 10.62 (310 %) |

⁷ Includes a 136 mm move at 100 mm/s (~1.4 s) before the circle, which dilutes the differences.

The long moves take the same time in every configuration: they run at their planned speed.

### Curves of short segments (`motion-metrics`): average speed and work per move

| Config | `poly055` (116 mm/s) | `poly1` (300 mm/s) | `poly02` (100 mm/s) | Time per move (`poly02`) |
|---|---|---|---|---|
| 50 kHz / 125 Hz | 98 mm/s | 161 mm/s | 38 mm/s | 5.9 ms |
| **50 kHz / 200 Hz** | 101-103 mm/s | 139-160 mm/s | 40-41 mm/s | 5.6-5.7 ms |
| 50 kHz / 250 Hz | 93-95 mm/s | 148-149 mm/s | 38 mm/s | 5.9 ms |
| 50 kHz / 500 Hz | 87 mm/s | 132 mm/s | 34 mm/s | 6.7 ms |
| 62.5 kHz / 250 Hz | 92 mm/s | 141 mm/s | 35 mm/s | 6.4 ms |
| 100 kHz / 250 Hz | 76 mm/s | 116 mm/s | 29 mm/s | 7.7 ms |
| 100 kHz / 500 Hz | 70 mm/s | 99 mm/s | 25 mm/s | 8.8 ms |
| 50 kHz / 200 Hz, input shaping | 90 mm/s | 141 mm/s | 36 mm/s | 6.2 ms |
| 50 kHz / 250 Hz, input shaping | 85 mm/s | 133 mm/s | 33 mm/s | 6.8 ms |

Input shaping: ZVD at 40.01 Hz, damping 0.15 (`M593 F40.01 D0.15`), with `with-input-shaping` and
`with-pressure-advance` (pressure advance only acts on extrusion, absent from these workloads).

- The throughput slowdown keeps each segment at least as long as the work per move, so the dense
  curves run below their programmed speed: ~40 mm/s for 0.2 mm chords (5.6 ms per move) and
  ~100 mm/s for 0.55 mm chords. On the SKR Mini E3 the same curves ran at 31 and 56 mm/s.
- In every configuration: no ticker stall during the motion (one of 5-9 ms at the start of each
  workload, after `M800 S0`), no full stop, planner runs of 1.1-2.1 ms on average and up to 31 ms
  (look-ahead chaining), well inside the 120 ms step queue. A starved gap of 74-200 ms (the queue
  empty between two moves) appeared once at the start of `long300` with sampling of 250 Hz or more
  (not with input shaping), never during the motion.

## Interactions and limits

- **The planner is the bottleneck on dense curves**: ~5.5 ms of work per move caps segments of
  0.2 mm at ~40 mm/s. A shorter look-ahead (`SEGMENT_QUEUE_SIZE`, 40) or a cheaper chaining would raise
  it. That is planner work, beyond the frequencies.
- **Step ticker interrupts of up to 50-78 µs** (`M800` isr max) in every configuration of this
  benchmark, against a 20 µs tick: a few ticks were late, independently of the frequencies. The cause
  was the code fetched from the flash (16 KB XIP cache): the interrupt now runs from RAM (2026-11-28,
  "Step interrupt in RAM" in the [README](README.md)) and its worst case is 15-22 µs at 50 kHz / 200 Hz,
  with the same throughput. The other measurements of this file are unchanged.
- **Micro-stepping**: the step rates, and with them the max feed rate and the jitter, scale with the
  steps per mm. With 32 micro-steps (160 steps/mm) 50 kHz caps the feed rate at 312 mm/s. Keep 16
  native micro-steps and let the TMC2209 interpolate to 256 (on for every axis by default,
  `TMC_INTERPOLATE_ALL_AXES`).
- **Slow moves**: no move runs slower than the rest speed (5 mm/s for X/Y at 200 Hz). For slower
  moves (CNC, engraving), 125 Hz gives 3.1 mm/s, with errors of up to 0.8 % of a step period for the
  usual profiles (2.9 % at 100000 mm/s³).
- **Not measured**: the heaters' control and the drivers' replies (bare board). They add little CPU
  (a PID update per second per heater, a TMC check after 2 s of idleness).
- **`motion-metrics`** adds ~1.2 µs per tick and work per window: the speeds measured with it are
  4-10 % below the production ones.

## Reproduce

```shell
# Production build with the micro-benchmarks, as measured (unpowered drivers: TMC_INIT_VERIFY=false)
touch hwi-boards/printhor-hwi_rp_2040/src/board_skr_pico/mod.rs
TMC_INIT_VERIFY=false STEP_PLANNER_CLOCK_FREQUENCY=50000 MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY=200 \
U_SEGMENT_QUEUE_SIZE=24 cargo build --bin printhor --target thumbv6m-none-eabi --profile release-opt \
  --no-default-features --features skr_pico_v1_fdm,mcu-bench,debug-skip-homing --target-dir target/pico_bench
hwi-boards/printhor-hwi_rp_2040/flash-picotool.sh target/pico_bench/thumbv6m-none-eabi/release-opt/printhor
# Add motion-metrics to the features for M800
```

On the board: `M801` before any move (parked), right after a move (ticker idle) and 0.3 s after
starting `G1 X190 F18000` from X30 (cruising) gives the ticker load. `M800 S0` before a workload and
`M800` after it give its metrics. The host scan of the profile tracking runs
`rest_to_rest_jumps_with(period_us, a, j)` of `step_timing_tests.rs` with `TICK_US` and `SPM` set to the
board values (20 µs, 80 steps/mm).
