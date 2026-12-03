# System architecture

This document describes how the firmware is organized at run time: the crates, the boot, the async
tasks, the shared controllers, the event bus, the deferred answers, the state machines and the
motion pipeline. The mathematics of the motion are in [MOTION_PROFILE.md](MOTION_PROFILE.md), and
the features built on top of it in [INPUT_SHAPING.md](INPUT_SHAPING.md),
[PRESSURE_ADVANCE.md](PRESSURE_ADVANCE.md) and [PID_AUTOTUNE.md](PID_AUTOTUNE.md).

![The motion pipeline: components and data objects](img/printhor_motion_high_level_architecture.png "The motion pipeline")

The diagram shows the motion pipeline, which is described in [The motion pipeline](#the-motion-pipeline):

* **Green, thread mode**: the Embassy tasks. `task_control` hands the G-code to the processor, which
  asks the `MotionPlanner` to plan the moves; the planner owns the configuration, the status (the
  positions, the plane of the arcs...) and the `MotionDriver` (the step actuator, the drivers, the
  probe and the tool controllers), and it answers late through the defer channel. `task_stepper`
  takes each queued `Segment`, computes its `HybridMotionProfile`, samples it into windows and turns
  each window into a `StepPlan`.
* **Grey, the step interrupt**: the ticker calls `do_tick`, which lets the step executor
  (`STEP_DRIVER`) emit the due pulses through the board's step actuator and apply the tool actions
  at the junctions of the moves.
* **Bottom**: the data objects a move goes through, from the G-code line to the pulses, with the
  formula of each transformation.

The diagram is generated from
[`printhor/design/PrinthorMotionHighLevelArchitecture.drawio`](../printhor/design/PrinthorMotionHighLevelArchitecture.drawio)
(draw.io, with the math typesetting enabled for the formulas).

## Layers

| Layer | Crate | Role |
|---|---|---|
| Firmware | `printhor` | The G-code processing, the motion planning and execution, the controllers and the tasks. One binary for every board |
| Hardware abstraction (HWA) | `printhor-hwa-common` | The board contract (`HwiContract`), the event bus, the defer channel, the kinematics and the math types (f32, f64 or 128-bit fixed point) |
| Utilities | `printhor-hwa-utils`, `printhor-hwa-common-macros` | The controller wrappers, the mutex strategies and the `make_static_*` macros |
| Hardware interface (HWI) | `hwi-boards/printhor-hwi_*` | One crate per board family: pins, peripherals, clocks, interrupts and the machine defaults |

The board is chosen at build time with a cargo feature (`skr_mini_e3_v3`, `mks_robin_nano`,
`skr_pico_v1`, `nucleo64-l476rg`, `native`...). `printhor/src/bin/hwa/hwi/mod.rs` re-exports the
matching HWI crate as `hwa::hwi`, whose `Contract` type implements `HwiContract`. Every other
difference between the boards is expressed through the constants and the types of that contract: the
firmware never names a board.

## Boot

`printhor_main` (`printhor/src/bin/printhor.rs`):

1. Initializes the logger and the heap. `Contract::init()` brings the board up and returns an
   `HwiContext`, with its peripherals already wrapped as controllers.
2. Publishes `SYS_BOOTING`, builds the shared controllers (motion planner, heaters, fans, laser,
   coolant, SD card, print job...), loads the stored settings (`with-eeprom`) and spawns the tasks.
3. Publishes `SYS_READY`. From then on the main task only feeds the watchdog, every 2 s. With
   `with-motion-core` the board feeds it instead, and only while a heartbeat of the motion core
   advances, so that a stalled core resets the machine.

If the start fails, the main task parks without feeding the watchdog: the boards with an
independent watchdog reset.

## Tasks

Every task is an Embassy task on the thread-mode executor. The step ticker is an interrupt (see
[The motion pipeline](#the-motion-pipeline)).

| Task | Feature | Role |
|---|---|---|
| `task_control` | always | Reads the G-code lines of every channel (USB, UARTs) through a multiplexed input stream, parses and executes them, and answers `ok` / `Error:` |
| `task_print_job` | `with-print-job` | Streams a G-code file from the SD card (`M23`/`M24`) into the same processor, as a blocking issuer |
| `task_stepper` | `with-motion` | Executes the planned moves: samples their motion profiles into step windows and feeds the step executor. Disables the steppers and parks the ticker after 10 s without motion |
| `task_defer` | `with-motion` or a heater | Writes the late `ok` of the commands whose answer was deferred (see [Deferred commands](#deferred-commands)) |
| `task_temperature` | `with-hot-end` / `with-hot-bed` | Every 500 ms: samples each heater, checks the protections, runs the PID and reports `M303`. Also the hot-end auto fan (FAN1 above 50 °C, `with-fan-extra-1`) |
| `task_trinamic` | `with-trinamic` | Configures the TMC drivers once powered and checks their health while the machine is idle; owns `TMC_OK` |
| `task_motion_core` | `with-motion-core` | Runs the motion commands and queues the moves on the motion core (see [Dual core](#dual-core-with-motion-core)) |
| `task_motion_broadcast` | `with-motion-broadcast` | Sends the motion samples to external devices (e.g. the I2C servo drivers of a robot) |
| `task_integration` | tests, `integration-test` | Scripted scenarios on the native simulator |

## Controllers

The peripherals of a microcontroller live forever and many of them are shared: the same timer drives
the heaters and the fans, the same SPI bus the SD card and a display. In Rust everything has a single
owner and a lifetime, so printhor wraps every shared resource, stateful or not (a pin, a bus, a PWM
timer), and the adaptors built on them (a PWM controller, a heater), in controllers:

- `StaticSyncController<S>` and `StaticAsyncController<S>` (`printhor-hwa-utils`) are cheap `Clone`
  handles to a single `'static` resource. `S` is a **mutex strategy** (`SyncStandardStrategy`,
  `AsyncStandardStrategy`, `AsyncHoldableStrategy`) over a mutex type chosen by the board:
  `*NoopMutexType` when everything runs on one executor, `*CsMutexType` (critical section) when the
  resource is also used from an interrupt or from the other core.
- The `make_static_ref!`, `make_static_sync_controller!` and `make_static_async_controller!` macros
  allocate the resource in a `static` cell: no heap is involved.
- Each board decides its strategies in its `types.rs`. For instance, the PWM timer shared by the
  heaters and the fans uses a critical section strategy, because the fans (as the laser and the
  coolant) are also switched by the step interrupt.

Controllers are built on top of controllers. The SD card is the most telling case: on most boards
it talks to the MCU through an SPI bus that may be shared with other devices:

```text
StaticAsyncController[SDCardController]   a cloneable, shareable handle to a single controller
  └─ StaticAsyncController[SDCard]        the stateful controller (open files...)
       └─ StaticAsyncController[Device]   the device, which can be shared
            ├─ CSPin                      the owned chip select pin
            └─ StaticAsyncController[SPI] the bus, shared with the other devices on it
                 └─ SPI                   the owned bus peripheral
```

A **single** `StaticAsyncController[SPI]`, built by the HWI layer, can then be shared by
**different** high level controllers, such as the SD card and a display.

## Event bus

The event bus (`printhor-hwa-common/src/event_bus.rs`) holds the machine status as a set of
`EventFlags` and broadcasts every change to its subscribers (an Embassy pub/sub channel).

| Flag | Meaning | Set / cleared by |
|---|---|---|
| `SYS_BOOTING`, `SYS_READY`, `SYS_BOOT_FAILURE` | Boot progress | `printhor_main` |
| `SYS_ALARM` | The machine is halted: heaters off, motion discarded, position lost | Set by a heater fault, `M112`, a failed homing or a motion that never got ready; cleared by `M999` |
| `ATX_ON` | The power supply is on | `M80` / `M81` (`with-ps-on`); set at boot with `with-ps-on-default-on` |
| `TMC_OK` | Every TMC driver is configured and healthy | `task_trinamic`. Always set without `with-trinamic` (`EventFlags::INITIAL`) |
| `HOMING`, `MOVING` | Motion in progress | Motion planner, `task_stepper` |
| `MOV_QUEUE_EMPTY`, `MOV_QUEUE_FULL` | Motion queue level | Motion planner |
| `JOB_PRINTING`, `JOB_PAUSED`, `JOB_COMPLETED` | SD print job state | `task_print_job` (`M23` selects, `M24` starts or resumes, `M25` pauses) |
| `DRY_RUN` | Moves are planned and tracked but not stepped (`M37`) | G-code processor |
| `HOT_END_TEMP_OK`, `HOT_BED_TEMP_OK` | The heater holds its target (within its window) | Heater controllers |

A change is published as an `EventStatus`: a pair `(flags, mask)` where only the bits in `mask`
change. `EventStatus::containing(F)` sets `F`, `EventStatus::not_containing(F)` clears it, and both
can be chained (`containing(A).and_not_containing(B)`). Readers either query the status
(`get_status`, `has_flags`) or subscribe and wait for a combination: the stepper, for instance, waits
for `MOTION_READY_FLAGS` (`TMC_OK`, plus `ATX_ON` with `with-ps-on`), with a timeout, before
stepping. The channel holds a single pending status, so a short-lived transition may go unnoticed
by a subscriber: code that must not miss one observes its effect instead.

## Deferred commands

A host sends a line, waits for its `ok`, then sends the next one. Some commands take long to complete
(`G28`, `G4`, `M109`, `M190`, `M303`...), and some moves can not be accepted at once (the motion
queue is full). Instead of blocking the input, those commands are answered later:

1. The processor returns `CodeExecutionSuccess::DEFERRED(status)`, and the controller involved
   sends `DeferEvent::AwaitRequested(action, channel, order_num)` to the defer channel. `task_control`
   writes nothing.
2. When the action completes (the move is executed, the temperature is reached, a queue slot is
   freed...), the controller sends `DeferEvent::Completed(action, channel, order_num)`.
3. `task_defer` counts the pending actions per channel and kind (`DeferAction`: `Homing`,
   `RapidMove`, `LinearMove`, `Dwell`, `SetPosition`, `HotEndTemperature`, `HotBedTemperature`) and
   writes the `ok` to the channel that issued the command.

The other outcomes are `OK` and `QUEUED` (`task_control` answers `ok` at once), `CONSUMED` (the
command already wrote its own answer, e.g. `M105`) and an error (`task_control` writes the error,
then `ok`, so that hosts never stall).

A **blocking issuer** (the print job) is never deferred: it simply awaits the slot or the completion,
and needs no answer.

## State machines

### Heaters

Each heater (`printhor/src/bin/hwa/controllers/heater_controller.rs`) has two state machines,
updated every 500 ms by `task_temperature`:

- **Control**: `Duty` (off) → `Targeting` (heating or cooling towards the target) → `Maintaining`
  (within `HOT_*_TEMP_WINDOW` of the target, `HOT_*_TEMP_OK` set). A PID drives the PWM within
  ±10 °C of the target, full on or off outside that range.
- **Protection**: `Inactive` → `FirstHeating` (watched: it must rise `WATCH_TEMP_INCREASE` every
  `WATCH_TEMP_PERIOD_S`) → `Stable` (runaway protection: it may not stay below
  `target − hysteresis` longer than `THERMAL_PROTECTION_PERIOD_S`).

A fault (`MaxTemp`, `MinTemp`, `SensorError`, `HeatingFailed`, `ThermalRunaway`) is latched, shuts
the heater down and raises `SYS_ALARM`: the processor then halts the machine (every heater off,
motion discarded, steppers disabled) and reports `Error:<reason>` / `Error:Printer halted. kill() called!`.
See [thermal_sensors.md](thermal_sensors.md).

### Machine

- **Halted** (`SYS_ALARM`): only a few commands are accepted (`M105`, `M115`, `M503`, `M112`,
  `M999`...); the others are rejected with `echo: Printer halted. Send M999 to resume`. `M999` clears
  the heater faults and the alarm. The position is lost, so homing is required before moving.
- **Not homed**: moves are rejected (`HomingRequired`) until `G28` (or until `G92` sets a position).
- **Not ready for motion**: without `TMC_OK` (or `ATX_ON` with `with-ps-on`) the motion waits, for a
  bounded time; on timeout the alarm is raised.

## The motion pipeline

```text
 G-code line ─► GCodeProcessor ─► MotionPlanner ──────────► task_stepper ──────────► STEP_DRIVER ──► step ISR
                 (parse, check)    kinematics, limits,        profile of the head    queue of step   one tick at
                                   plane of the arcs;         move, sampled every    windows         f_ticker:
                                   ring buffer of             1/f_sampling into      (U_SEGMENT_     the pulses and
                                   SEGMENT_QUEUE_SIZE         step windows (+ input  QUEUE_SIZE)     the tool actions
                                   moves, look-ahead          shaping, pressure
                                   chaining                   advance)
```

1. **Planning** (`hwa/controllers/motion_control/motion_planner.rs`). A move is checked (homing,
   power, cold extrusion, soft end-stops), converted by the kinematics (Cartesian, Core-XY, delta,
   anthropomorphic) and limited by the speed, acceleration and jerk of each axis. Arcs (`G2`/`G3`)
   are split into short linear moves in the plane selected with `G17`/`G18`/`G19`
   (`motion_control/arc.rs`), and Bézier splines (`G5`) in the XY plane. Each move is queued as a
   `Segment` (a unit direction vector and a distance, with its entry and exit speeds and
   accelerations) in a ring buffer of `SEGMENT_QUEUE_SIZE` entries. With `with-motion-chaining` the
   queued moves are re-planned in batches (look-ahead), so that they keep their speed and
   acceleration through the corners; the **throughput slowdown** stretches very short moves so
   that the planner keeps the queue about half full.
2. **Sampling** (`tasks/task_stepper.rs`). The stepper task takes the head move, computes its
   hybrid profile (a double S-curve, or a polynomial blend when it starts or ends accelerating) and
   evaluates it at `MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY`. Each sample interval becomes a step
   window: the steps of every motor, with a step rate that varies linearly from the speed at the
   start of the window to the speed at its end (a second-order DDA, `motion/micro_segment_interpolation.rs`).
   The pressure advance (`with-pressure-advance`) adds the lead of the extruder, and the input
   shaping (`with-input-shaping`) filters the shaped axes.
3. **Stepping** (`hwa/controllers/motion_control/motion_step_plan_executor.rs`). The windows are
   queued in `STEP_DRIVER` (up to `U_SEGMENT_QUEUE_SIZE`). The step ticker, a timer interrupt at
   `STEP_PLANNER_CLOCK_FREQUENCY`, calls `do_tick`, which emits the due pulses. The tool actions
   (`M106`/`M107`, `M3`/`M4`/`M5`, `M7`/`M8`/`M9`) travel with the motion and are applied by the
   interrupt between two windows, exactly where the motion reaches them: the laser power follows
   the speed of each window in `M4`, and the coolant output (`with-coolant`) is switched there.
   With input shaping they are delayed by the lag of the shaped motion, so that they follow the
   head. On the RP2040 boards the code of the interrupt runs from RAM, away from the misses of the
   flash cache (see the [board README](../hwi-boards/printhor-hwi_rp_2040/README.md#step-interrupt-in-ram)).
4. **Completion**. When a move ends the planner frees its slot, publishes the flags and sends the
   deferred `Completed` events.

After 10 s without motion the stepper task disables the steppers and parks the ticker; the next move
resumes it. The frequencies are a trade-off between the step timing precision and the CPU load:
each board documents its measurements (`SKR_perf.md`, `MKS_perf.md`, `SKR_PICO_perf.md` in the board
directories).

## Dual core (`with-motion-core`)

Only on the BTT SKR Pico V1.0 (RP2040), where it is the default of the profiles. The motion runs on
core 1 and the rest on core 0 (`tasks/task_motion_core.rs`):

- **Core 1**: the motion queue (throughput slowdown, corner projections, look-ahead chaining), the
  stepper task and the step ticker interrupt, plus the motion commands that compute their own start
  (`G2`/`G3`/`G5`, `G4`, `G10`/`G11`, `G28`, `G30`, `G92`) and every move of a print job. Core 0
  awaits their result.
- **Core 0**: the I/O, the G-code parsing, every other command, the heaters, the drivers, the
  settings and the watchdog. It also **builds** the `G0`/`G1` moves of a host (checks, kinematics,
  limits, rates), hands them to core 1 through a one-slot inbox, and answers `ok` while core 1
  queues them.
- The order of the effects does not change: any command that does not run on core 1 first waits
  until the moves already handed over are queued (`barrier`).
- Every controller shared by both cores uses a critical section mutex (an RP2040 hardware
  spinlock). Spawning on core 1 requires `Send`, so the compiler rejects any single-core lock left
  over.
- The watchdog is only fed while a heartbeat of core 1 advances.

The measurements and the trade-offs are in the
[SKR Pico README](../hwi-boards/printhor-hwi_rp_2040/README.md#dual-core-with-motion-core).
