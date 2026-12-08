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

Added on 2026-12-08. Off by default since 2026-12-10 (no longer in `skr_mini_e3_v3_base`): add it
to the features. `firmwares/P3Steel-skr_mini_e3_v3.conf` still has it.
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

## Step interrupt baseline (Phase 0 of `isr_plan.md`, 2026-12-08)

The baseline every later change of the step engine is compared with: what one tick of the step
interrupt costs, Klipper's step rate benchmark, and how late the ticks start.

### Setup

- The `firmwares/P3Steel-skr_mini_e3_v3.conf` build (40 kHz, 125 Hz, 16 windows, `motion-in-ram`)
  without `with-trinamic`, plus `mcu-bench` and `debug-skip-homing`; `motion-metrics` added for the
  `M800` figures. The drivers were left as they were (no UART set-up): the figures are the MCU's.
- The workloads of [Setup](#setup) above (`long300`, `poly055`, `poly1`, `poly02`), streamed over
  USB after `G28`, with `M800 S0` before each one and `M800` after it.

### Method

- **Exact cost per tick** (`M801`): an integer loop is timed with the ticker running against the
  ticker paused, the motors parked: `cost = period × (1 − t_paused / t_running)`, exception entry
  and exit included. While it runs, the executor steps a window on every tick for 0 to 4 motors
  (drivers disabled, a multiple of 2048 steps per motor: the drivers' micro-step counters return
  to where they were).
- **Klipper's step rate** (`M801`): the shortest ticker period at which 1 and 3 motors step on every
  tick for 4096 ticks without losing one (the wall clock within 0.1 % + 4 µs of the ticks), by
  bisection; `steps/s = steppers × 64 MHz / interval`. One step is one pin toggle (`dedge`), as in
  Klipper's benchmark (`invert_step=-1`). Each period is tried twice: another interrupt can only
  make a run fail.
- **Ticks in the workloads** (`M800`, `motion-metrics`): SysTick's count at the start and at the end
  of `do_tick` gives the cycles inside it, per kind of tick, and the *entry*: the cycles from the
  tick to `do_tick`. Its minimum is the exception entry; the rest is a delay.
- **What delays a tick** (a temporary experiment, not in the code): a naked SysTick trampoline kept
  the stacked PC, LR and xPSR of the latest tick so far, and timed the gap between ticks with TIM4
  (embassy-time's 1 MHz counter). DBGMCU must freeze TIM4 in a debug halt: every `probe-rs read`
  halts the core and otherwise shows up as a 12 ms gap.

### Cost per tick (exact, production interrupt)

| Tick | Cycles | µs | CPU at 40 kHz |
|---|---|---|---|
| Idle (no plan) | 330 | 5.2 | 20.6 % |
| 1 motor stepping | 440 | 6.9 | 27.5 % |
| 2 motors | 549 | 8.6 | 34.3 % |
| 3 motors | 658 | 10.3 | 41.1 % |
| 4 motors | 765 | 12.0 | 47.8 % |

330 cycles plus ~109 per motor stepping, identical to the cycle over three runs. With
`motion-metrics` the idle tick costs 515 cycles (32.2 %): its bookkeeping takes 185 cycles per tick
(the two `embassy_time` reads it had before took ~225).

### Klipper's step rate benchmark

| | Printhor (fixed 40 kHz tick, period swept) | Klipper on the G0B1 | Ratio |
|---|---|---|---|
| 1 stepper | **150 K steps/s** (427 cycles) | 1.10 M (58) | 7.3× |
| 3 steppers | **298 K steps/s** (644 cycles) | 790 K (243) | 2.65× |

The interval is a little shorter than the exact cost (427 against 440): back to back, the ticks
chain without the full exception exit and entry, and the loop does not refetch its code after each
one. With `motion-metrics`: 105 K (611 cycles) and 225 K (852).

### Ticks in the workloads (`M800`, cycles)

| Workload | Load | Idle | `s0` | `s1` | `s2` | Longest (`tick_max`) | Entry min / avg / max | Lost |
|---|---|---|---|---|---|---|---|---|
| `long300` | 23.6 % | 266 | 273 | 384 | 485 | 1447 | 47 / 54 / 994 | 0 |
| `poly055` | 22.2 % | 266 | 287 | 417 | 484 | 1444 | 47 / 54 / 856 | 1¹ |
| `poly1` | 22.5 % | 266 | 280 | 416 | 487 | 1374 | 47 / 54 / 858 | 1¹ |
| `poly02` | 21.0 % | 266 | 283 | 411 | 488 | 1494 | 46 / 54 / 917 | 1¹ |

Averages inside `do_tick` per kind of tick: `s0` a window without a step in that tick, `s1`/`s2`
steps on 1/2 motors (only X and Y move). The longest ticks (1360–1500 cycles, 94 % of the period)
are window changes.

¹ `lost` compares the tick count with the time the ticker ran: one tick of resolution. The exact
check (the TIM4 gaps) found none lost: the longest gap between two ticks was 37–39 µs, under two
periods.

`M800`'s load misses the exception return, ~20 cycles per tick (1.3 points): idle 47 + 266 = 313
against 330 exact. It leaves its own bookkeeping out too, so it reads what a production build costs.

### What delays the ticks

| Build | Longest entry | What ended the delay |
|---|---|---|
| `motion-metrics`, before the fix | 1303 cycles (20 µs) | The metrics' own critical section in the stepper task: LLVM sank the soft-float arguments of `record_segment` into it. Fixed (`black_box`) |
| `motion-metrics` | 856–994 (13–16 µs) | embassy-time: `_embassy_time_schedule_wake` → `set_alarm` (thread mode) and the TIM3_TIM4 alarm interrupt |
| Production, before the priority fix | 983–1029 (15–16 µs) | The TIM3_TIM4 interrupt, at SysTick's level (thread mode was idle in `wfe`, or in plain code) |
| Production, the interrupts below SysTick (set live through the probe, as the fix now does) | 823–986 | Their critical sections: TIM3_TIM4 after its `msr primask`, `schedule_wake` |

**The longest critical section is embassy-time's, ~1000 cycles (15–16 µs)**: the 32-entry generic
timer queue (`generic-queue-32`) and `set_alarm`, in thread mode and in its interrupt. At 40 kHz it
delays a step by up to 16 µs without losing it. At 100 kHz (640 cycles) it would lose ticks.

**Interrupt priorities (fixed).** embassy-stm32 0.6 encodes `Priority` for 4 priority bits on every
chip, and the G0B1 has 2: `P0`–`P3` become level 0 and `P4`–`P7` level 1 (read back from the NVIC
on the board). SysTick (byte 2) was at level 0, and so were TIM3_TIM4 (`P3`), DMA1_CH1 (embassy's
default for every DMA channel) and I2C1 (its reset value): SysTick could not preempt them. Now
(`irq_priority` in `board_stm32g0/mod.rs`) SysTick is alone at level 0, the time driver at 2, and
USB, the UARTs, SPI, I2C and every DMA channel at 3 (the executor of `with-motion-broadcast` would
take 1). Read back on the board: SHPR3 0x00, TIM3_TIM4 0x80, every other enabled interrupt 0xC0.
It shortens the longest delay by 40–100 cycles in a production build. The critical sections
remain.

## Step interrupt, Phase 1 of `isr_plan.md` (lean tick, 2026-12-08)

The same setup and method as the [baseline](#step-interrupt-baseline-phase-0-of-isr_planmd-2026-12-08)
(40 kHz, 125 Hz, 16 windows, `motion-in-ram`, no `with-trinamic`, `mcu-bench` and
`debug-skip-homing`; `motion-metrics` for `M800`), except the position: `G92 X110 Y110 Z0` with the
head centred by hand, instead of `G28`.

What changed in the tick: the window runs in its slot of the queue (no copy of the plan at a
window change), only the channels that step are in it (dense), the rate of the DDA is a 32-bit add
(the window producer keeps it in range), the step pins are toggled with one `BSRR` store
(`HwiContract::step_toggle_direct`, every SKR step pin is on GPIOB), no `RefCell` in the tick, the
SysTick handler in RAM, and the ticker stops when there is nothing to step
(`HwiContract::TICKER_STOPS_WHEN_IDLE`). embassy-time's alarm interrupt, its timer queue and the
wake path (waker, executor waker, pender) run from RAM (`ram_code.x`).

### Cost per tick (`M801`, exact)

| Tick | Phase 0 | Phase 1 | CPU at 40 kHz |
|---|---|---|---|
| Idle (no plan) | 330 | **0**: the ticker is stopped | 0 % |
| 1 motor stepping | 440 | **223** | 13.9 % |
| 2 motors | 549 | **254** | 15.8 % |
| 3 motors | 658 | **284** | 17.7 % |
| 4 motors | 765 | **316** | 19.7 % |

~192 cycles plus ~31 per motor stepping (was 330 plus ~109).

### Klipper's step rate benchmark

| | Phase 0 | Phase 1 | Klipper on the G0B1 |
|---|---|---|---|
| 1 stepper | 150 K steps/s (427 cycles) | **306 K** (209 cycles) | 1.10 M (58) |
| 3 steppers | 298 K steps/s (644 cycles) | **708 K** (271 cycles) | 790 K (243) |

### Ticks in the workloads (`M800`, cycles)

| Workload | Load | `s0` | `s1` | `s2` | Longest (`tick_max`) | Entry min / avg / max | Lost | Stalls |
|---|---|---|---|---|---|---|---|---|
| `long300` | 12.1 % (23.6) | 156 | 178 | 209 | 757 (1447) | 31 / 38 / 743 (994) | 0 | 0 ms (60) |
| `poly055` | 11.4 % (22.2) | 161 | 198 | 208 | 766 (1444) | 30 / 38 / 711 (856) | 0 | 65 ms (350) |
| `poly1` | 10.9 % (22.5) | 159 | 197 | 210 | 755 (1374) | 29 / 37 / 689 (858) | 0 | 59 ms (202) |
| `poly02` | 11.2 % (21.0) | 160 | 195 | 213 | 648 (1494) | 29 / 37 / 700 (917) | 0 | 67 ms (511) |

Phase 0 in parentheses. The idle tick (179 cycles) now runs once per stop of the ticker. The
longest ticks are window changes. `lost` is now exact: each run of the ticker counts the ticks
from its start to the tick that stopped it, rounded (the work of that tick and the time stamps are
no longer counted as time the ticker ran).

The planner gets the CPU the tick gave back: the stalls of the curves fell to a third or less.
The job times vary by a few percent from run to run (two Phase 1 runs: `poly055` 3.82/3.76 s,
`poly1` 2.00/2.20 s, `poly02` 4.53/4.60 s, against 4.28, 2.14 and 5.09 s in Phase 0).

### Round 2: the direction pins and the tick's critical section (2026-12-09)

The direction pins are set with one `BSRR` store per port at a window change
(`HwiContract::set_direction_direct`; `STEP_PINS_DIRECT` replaces `STEP_TOGGLE_DIRECT`), instead of
the actuator's mutex and an embassy `set_level` per pin. The tick runs without a critical section of
its own when nothing that touches the motion state can preempt it (`HwiContract::TICKER_EXCLUSIVE`:
SysTick alone at the highest priority on a single core). And the tick looks the window up once.

| Workload | Longest tick (`tick_max`) | `max` | Entry max | Load | Stalls |
|---|---|---|---|---|---|
| `long300` | **597** (757) | 9.7 µs (12.3) | 688 (743) | 12.1 % (12.1) | 0 ms (0) |
| `poly055` | **597** (766) | 9.7 µs (12.4) | 695 (711) | 11.5 % (11.4) | 63 ms (65) |
| `poly1` | **596** (755) | 9.7 µs (12.2) | 700 (689) | 11.0 % (10.9) | 35 ms (59) |
| `poly02` | **596** (648) | 9.7 µs (10.5) | 734 (700) | 11.4 % (11.2) | 58 ms (67) |

Round 1 in parentheses. The longest ticks, the window changes with a change of direction, are
~160 cycles shorter (the direction pins alone took up to ~250 cycles). The steady tick is the same
(`M801`: 223, 254, 284 and 316 cycles; Klipper's method 306 K and 708 K steps/s): the critical
section was a few cycles, as was the second look-up. Flash: +60 bytes. The entry delays are still
embassy-time's critical section (below). Measured before a fix of the direct path (it missed
`STEPPER_DIR_INVERTED`, so Y, inverted on the P3Steel, turned the other way): the fix adds an `XOR`
at a window change and leaves the tick as it is.

### A 100 kHz tick, measured (2026-12-09)

The round 2 build with `STEP_PLANNER_CLOCK_FREQUENCY=100000` (640 cycles per tick):

| Workload | Load | Lost ticks | Stalls (episodes) | Time | Planned |
|---|---|---|---|---|---|
| `long300` | 25.4 % | 64 | 0 ms (2) | 11.63 s (11.58) | 11479 ms (11479) |
| `poly055` | 25.6 % | 20 | 196 ms (16) | 6.37 s (4.15) | 6067 ms (4111) |
| `poly1` | 26.8 % | 25 | 212 ms (15) | 4.14 s (2.24) | 3918 ms (2195) |
| `poly02` | 23.4 % | 45 | 254 ms (29) | 8.22 s (5.03) | 7146 ms (4987) |

40 kHz in parentheses. Not yet:
- **Lost ticks**: embassy-time's critical section (up to ~740 cycles) is longer than a period, so a
  tick is lost now and then. A lost tick shifts the steps after it by 10 µs (the position stays
  exact: back at the centre, `Count: X:8800 Y:8800`).
- **The curves take 1.5–1.8 times longer**: the interrupt takes twice the CPU (25 % against 11 %),
  and the planner, the limit on this board, no longer keeps up: 15–29 stall episodes against one,
  and more moves planned down to a stop.

### The floor of a fixed tick

The 1-motor path of the tick is ~120 instructions (counted in the disassembly), and ~22 more per
motor stepping; with the exception entry and exit (~30 cycles), 223 cycles. About a third of the
instructions are the state of the executor (ticker, tool delay line, end-stop watch, the window's
end), a quarter the look-up of the window and its lanes, a fifth the motor's DDA, a sixth the step
pins. The gate of `isr_plan.md` (≤ 100
cycles with 4 motors) leaves ~45 instructions for all of that and four DDAs: out of reach for a
tick that evaluates every motor on every tick. Inlining the window's end check, for example, moves
a few cycles around (1 motor −9, 4 motors +3).

### Still in the way of a 100 kHz tick (640 cycles)

- **embassy-time's critical section: up to ~740 cycles** (from ~1000). In RAM now; what is left is
  the generic queue scanning every pending timer (`schedule_wake`, then `next_expiration` and
  `set_alarm`) with the interrupts masked. A tick delayed by more than a period is lost (measured
  above).
- **The planner's CPU**: at 100 kHz the tick takes a quarter of the CPU while moving.
- The window change: up to ~600 cycles (round 2, from ~760). A long tick only delays the next one;
  it would lose one only past two periods.

## Step engine (`step-engine-dma`): its ceiling and `MAX_STEP_RATE` (2026-12-09)

The step engine (TIM1 and TIM2 fed by circular DMA, STEP on the timers' outputs: the
`TimerEncoder`) renders the steps from an interrupt at the highest priority, so its ceiling is the
CPU. Beyond it, the ring runs dry: the motors stop and start, and the host gets no answer until the
move ends. The planner caps every move at `MAX_STEP_RATE` steps per second of all the motors
together. The P3Steel's conf does not enable the engine (the step ticker at 40 kHz, above), so the
cap only applies to builds with `step-engine-dma`.

**Setup.**
- P3Steel, its conf without `with-trinamic` (pulsed) and with it (edge, the conf's mode),
  plus `step-engine-dma`, `motion-metrics`, and `MAX_STEP_RATE=0` (no cap).
- 80 steps/mm on X and Y. The 40 kHz tick bounds a motor at 40 K steps/s (500 mm/s).
- **The 24 V supply off**: nothing moved, the steps reached drivers without power.
  - With `with-trinamic`, motion waits for the drivers to be configured, which they can't be
    without power.
  - So the edge-mode image skipped their configuration and checks: a temporary patch of
    `task_trinamic`, not in the tree.
  - Checked on TIM1: its STEP channels in toggle mode (`CCMR1` = 0x3838).
- 300 mm moves at a given sum of steps per second, in three directions:
  - X alone;
  - X and Y with their steps apart (3-4-5);
  - X and Y together (45°).
- CPU: the engine's interrupt time (its µs clock, `M800`) over the move's time.
- On plan: one train, no underrun.
  - "Restarts": the trains ended with nothing to render (the planner or the stepper task behind,
    short of CPU), without underruns.

| | Edge (the conf's mode) | Pulsed |
|---|---|---|
| X alone, on plan up to | 40 K, the tick's limit (81 %) | 36 K (82 %); 38 K: restarts |
| X and Y apart (3-4-5), on plan up to | 36 K (83 %); 40 K: restarts; 48 K: underruns | 32 K (82 %); 36 K: restarts; 40 K: underruns |
| X and Y together (45°), on plan up to | 52 K (80 %); 56 K: restarts; 64 K: underruns | 48 K (81 %); 52 K: restarts; 56 K: underruns |
| CPU at 8 K / 16 K / 24 K / 28 K (worst direction) | 33 / 50 / 65 / 71 % | 33 / 52 / 68 / 76 % |
| **`MAX_STEP_RATE`** (80 % of the worst ceiling) | **28000** (X alone at 350 mm/s) | **24000** (X alone at 300 mm/s) |
| At the cap, every direction (requests up to 80 K) | On plan, 71 % at most, host replies within 7 ms | On plan, 68 % at most, host replies within 5 ms |

- **Edge against pulsed:** edge is only 3–5 points cheaper. Here, unlike the MKS Robin Nano's `BSRR`
  encoder (two entries per step), the timer makes the pulse: one ring entry per step in both modes.
- **Without the cap:** X and Y at 500 mm/s (80 K steps/s, edge) ran in 195 trains with 145
  underruns, and a host reply waited 728 ms, the whole move.
- **The cost of a step:** the M0+ pays ~2 % of its CPU per 1 K steps/s, and ~15 % even with
  few steps (33 % at 8 K). The MKS's F407 pays 72 % at 64 K steps/s (`MKS_perf.md`).
- **The default follows the build:** with `with-trinamic` (edge) 28000, without it (pulsed) 24000.
  A pulsed override with `with-trinamic` (`STEP_PULSE_MODE`) keeps 28000, still on plan (76 %).

## Step engine against the step ticker on a batch of moves, the motors powered (2026-12-10)

The first run of the engine on this board (2026-12-09, before the fixes found on the MKS Robin
Nano) ran dry at speed: 237 underruns in 1091 trains, the moves at 81 % of their plan. The same
batch again, with the fixes and the cap, against the step ticker.

**Setup.**
- P3Steel, 24 V on, the head placed at X20 Y20 (`G92 X20 Y20 Z50`, Z does not move).
- Two images of the same tree (ab50baf), the P3Steel conf (edge mode, `with-trinamic`) plus
  `motion-metrics`:
  - **Step ticker**: Phase 1, 40 kHz.
  - **Engine**: plus `step-engine-dma`, its default cap (`MAX_STEP_RATE` 28000).
- **The batch** (322 moves, 1764 mm, streamed over USB, X and Y only):
  - X 100 mm and Y 120 mm at 200 mm/s, back diagonally at 150 mm/s;
  - three 212 mm diagonals and a 150 mm X move at 300 mm/s;
  - two moves at 50 and 120 mm/s;
  - three arcs of 20 mm radius (two halves at 80 mm/s, a full circle at 150 mm/s);
  - a zigzag of 60 moves of 0.5 mm at 100 mm/s;
  - back to X20 Y20 at 10 mm/s.
- `M122` (the drivers' MSCNT) before and after, `M800 S0` before and `M800` after, `M114` at the end.

| | Step ticker | Engine (edge, capped) |
|---|---|---|
| Trains / underruns | — | **1 / 0** |
| Planned / wall time | 22 235 / 22 061 ms (100.7 %) | 22 626 / 22 414 ms (100.9 %) |
| Gaps waiting for the planner | 0 | 0 |
| Stepping CPU | **12.0 %** (`M800` load) | **30.2 %** (the engine's interrupt: 6877 ms of 22 806) |
| Longest interrupt | 13.2 µs | 1230 µs (489 µs once bounded, below) |
| Interrupts | 890 865 ticks | 110 128, for 148 799 entries |
| Planner lock, avg / max | 1148 / 18 802 µs | 1395 / 21 708 µs |
| MSCNT before and after, `M114` | equal, exact | equal, exact |

- **The engine runs the batch clean now:** one train, no underrun, on plan, every step on its
  driver.
- **1.6 % slower than the step ticker** (planned +391 ms): the cap. The three diagonals at 300 mm/s
  ask 34 K steps/s, capped to 28 K (247 mm/s).
- **2.5 times the CPU of the step ticker:** 30 % against 12 %. The planner gets less of it: its lock
  is ~20 % longer.
- **Three interrupts for every four entries:** the timers raise the engine's flag at the end of
  every entry without an event (see the [ceiling](#step-engine-step-engine-dma-its-ceiling-and-max_step_rate-2026-12-09)).
- **The longest interrupt, 1.23 ms at the highest priority**, held off everything else (USB, the
  time driver). It was the start of the train: bounded (next section).
- Not measured: the motors' own lost steps (MSCNT only sees the drivers).

### The start of a train, bounded (2026-12-10)

**What it was.** A temporary breakdown of `M800` by kind of interrupt (removed since): the 1242 µs
interrupt was the start of the train from idle, 8 entries written and 322 ticks rendered.
- A move from rest starts slowly: its first steps are milliseconds apart.
- The start wrote 8 entries before the timers started, and a stretch without steps only becomes an
  entry every 41 ticks (`MAX_CLOCKS`, 1.02 ms), the first once twice that is rendered.
- So the interrupt rendered 8 ms of silence at the highest priority, while the motors stood still.

The longest refill was 498 µs (32 units of work, `REFILL_WORK`), and the interrupts that only
write outputs took 8 µs.

**The fix** (the engine's renderer, `isr_plan.md` *The start of a train, bounded*):
- while the entries ahead of the DMA last less than 2 ms (two `MAX_CLOCKS`), a long stretch without
  steps is written in entries of 4 ticks (100 µs);
- a start shares the work of one refill (32 units) between the entries before its timers start and
  the refill after them.

**On the board** (the same batch from X20 Y20; "After" is an image with a temporary breakdown by
kind of interrupt, the last column the final one, without it):

| | Before | After | After, the final image |
|---|---|---|---|
| Start of the train | 1242 µs | **355 µs** | (not broken down) |
| Longest refill | 498 µs | 489 µs | (not broken down) |
| Longest interrupt | 1242 µs | **489 µs** (a refill) | **487 µs** |
| Entries | 148 799 | 148 832 (+33, the short ones) | 148 829 |
| Engine busy | 6877–6999 ms | 6922 ms | 6831 ms |
| Underruns / of plan / MSCNT and `M114` | 0 / 100.9 % / exact | 0 / 100.9 % / exact | 0 / 100.9 % / exact |

- **The CPU does not change.** The few short entries are within the run-to-run spread.
- **+48 bytes** (the code the board runs from RAM).
- **Each interrupt is now at most 32 units of work, ~15 µs each.** A smaller budget would shorten
  the longest one at the cost of more refills.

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

The step interrupt baseline: the conf build (`tools/cicd_build_firmware.sh
firmwares/P3Steel-skr_mini_e3_v3.conf` builds it as published) with the features of its
`FEATURES` line, without `with-trinamic`, plus `mcu-bench,debug-skip-homing` (and `motion-metrics`
for `M800`). `M801` waits up to 15 s for the motors to park before it measures the step interrupt.
Run `M800 S0` again after an `M801`: its windows at short periods are in the tick counters.

The step engine against the step ticker: the conf's `FEATURES` line plus `motion-metrics`, with and
without `step-engine-dma` (touch the sources that read the build-time parameters between builds:
`MAX_STEP_RATE` is one). Stream the batch with `M800 S0` before it and `M800` after an `M400`.
