![Minimum Rust: 1.99](https://img.shields.io/badge/Minimum%20Rust%20Version-1.99-green.svg)
[![crates.io](https://img.shields.io/crates/v/prinThor.svg)](https://crates.io/crates/prinThor)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
![Discord Shield](https://discordapp.com/api/guilds/1169965662618259456/widget.png?style=shield)

<h3>Printhor: The highly reliable but not necessarily functional 3D printer and robotics firmware</h3>

<h5><p align="center"><i>If you are using this product or like the project, please <a href="https://github.com/cbruiz/printhor/stargazers">★</a> this repository to show your support! 🤩</i></p></h5>

# Overview

The Printhor HWI for Raspberry Pi RP2040 boards. One board per build, selected by a feature of
this crate:

| Board                                                  | Feature       | Firmware features (prinThor)     | Status     |
|--------------------------------------------------------|---------------|----------------------------------|------------|
| [Raspberry Pi Pico](#raspberry-pi-pico) (draft pinout) | `rp-2040`     | `rp-2040`                        | Draft      |
| [BTT SKR Pico V1.0](#btt-skr-pico-v10)                 | `skr_pico_v1` | `skr_pico_v1`, `skr_pico_v1_fdm` | Incubation |

Both share the USB device (`src/serial_usb.rs`): the CDC-ACM serial port and the reset interface of
the Pico SDK, so both are flashed without a debug probe with `flash-picotool.sh` (their cargo
runner), as described for the [SKR Pico](#build-and-flash).

# Raspberry Pi Pico

A bare Raspberry Pi Pico with a draft pinout: X/Y/Z step GPIO8/9/10, dir GPIO11/12/13, a common
enable GPIO2, end-stops GPIO3/6/7, PS-ON GPIO14, serial port 1 on UART0 (GPIO0/1) and serial port 2
on UART1 (GPIO4/5). Clock: 133 MHz (the PLL is set to it at start-up).

With `with-motion-broadcast` (which implies `with-i2c`), the motion is broadcast to a PCA9685 servo
driver on I2C0 (SDA GPIO16, SCL GPIO17; each axis drives the channel of its index, as on the
Nucleo-64 boards) by a task that runs alone on **core 1**, with its own executor: core 0 keeps the
step ticker, the planner and the I/O.

The I2C transfers are bounded in time (`BoundedI2c`): the embassy-rp driver has none, and a bus
held low (a device stuck in a transfer, SCL without pull-up) would block the broadcast task
forever. The timeout is twice the longest transfer plus 2 ms (14.6 ms at 100 kHz). On a timeout the
bus is recovered (up to 9 SCL clocks until a device stuck in a byte releases SDA, then a STOP) and
the controller is reset and configured again; then the transfers fail at once for 1 s (the bus is
down), so that the task keeps consuming the motion. A missing PCA9685 (no acknowledge) fails at
once, without a timeout.

Verified on hardware (2026-11-27, the generic pinout run on an SKR Pico, whose GPIO17 is a MOSFET
gate that holds SCL low): the start-up does not wait for the PCA9685, core 1 starts its executor and
the broadcast task follows the motion of core 0 to the end of each move (the servo channels read
back from RAM held the final X 50 / Y 20 mm), with the bus timing out.

# BTT SKR Pico V1.0

BigTreeTech SKR Pico V1.0: RP2040 (dual Cortex-M0+, run at 133 MHz, 264 KB of SRAM, 2 MB of
flash), 4 TMC2209 drivers on a single-wire UART (the Z driver feeds both Z connectors), hot-end and
bed heaters, 3 fans, a BLTouch header and the UART of the Raspberry Pi header. It has no SD card,
EEPROM, PS-ON connector, display header nor debug connector: it is **flashed through USB** and keeps
its settings in the flash. PS-ON (`with-ps-on`) goes to the RGB header (GPIO24, with 5 V and GND),
the only free signal: it excludes the laser, which uses the same header.

## Features

| Feature                | Support                                                                                         |
|------------------------|-------------------------------------------------------------------------------------------------|
| Motion                 | X, Y, Z, E. Cartesian (Ender-3 defaults) or Core-XY (`with-motion-core-xy-kinematics`, Voron V0.2 defaults) |
| TMC2209 (`with-trinamic`) | UART1 at 115200 baud (`TRINAMIC_UART_BAUD_RATE`), addresses X 0, Y 2, Z 1, E 3, Rsense 0.11 Ω; currents 580/580/580/650 mA (M907) |
| End-stops              | X-STOP, Y-STOP, Z-STOP or the probe signal, E0-STOP (filament). Pulled up, triggered when high  |
| Probe (`with-probe`)   | BLTouch on the probe header: servo PWM at 50 Hz. Its signal is the Z end-stop (see below)       |
| Heaters                | Hot-end (HE, TH0) and bed (HB, THB): 100 Hz PWM, NTC 100K B3950 with 4.7K pull-ups, 16× averaged ADC |
| Fans                   | FAN1: layer fan (`with-fan-layer`, M106). FAN2: extra fan 1 (`with-fan-extra-1`, M106 P1)        |
| Coolant (`with-coolant`) | FAN3: on with `M7`/`M8`, off with `M9`. It shares the PWM slice (and the 100 Hz) of the bed      |
| Laser (`with-laser-or-spindle`)   | TTL input of a laser module on the RGB header (5 V, GND, GPIO24: PWM 4A, 5 kHz): `M3`/`M4`/`M5`  |
| Settings (`with-eeprom`) | M500/M501/M502 in the last 4 KB sector of the first 2 MB of the flash                         |
| Host                   | USB CDC-ACM (`/dev/cu.usbmodemprinthor01`, `/dev/ttyACM0`), and the Raspberry Pi header UART (`with-serial-port-1`, 115200 baud) |
| Flashing               | USB, no probe: BOOTSEL + picotool. The firmware reboots itself in BOOTSEL mode on request (Pico SDK reset interface) |
| Dual core (`with-motion-core`) | Default: the motion queue, the stepping and the step ticker on core 1, the rest on core 0 (see below) |

Not available: serial port 2, SD card / print job, I2C, SPI (the build stops with a
message). Not driven: FAN3 without `with-coolant`, and the RGB LEDs (WS2812, GPIO24: the laser output with `with-laser-or-spindle`, or PS-ON with `with-ps-on`: one or the other).

## Pinout

| Function            | X      | Y      | Z                  | E0     |
|---------------------|--------|--------|--------------------|--------|
| STEP                | GPIO11 | GPIO6  | GPIO19             | GPIO14 |
| DIR                 | GPIO10 | GPIO5  | GPIO28             | GPIO13 |
| EN (active low)     | GPIO12 | GPIO7  | GPIO2              | GPIO15 |
| End-stop            | GPIO4  | GPIO3  | GPIO25 / GPIO22    | GPIO16 |
| TMC2209 UART address| 0      | 2      | 1                  | 3      |

| Function                    | Pin                                        |
|-----------------------------|--------------------------------------------|
| TMC2209 UART (UART1)        | TX GPIO8 (through 1K), RX GPIO9            |
| Hot-end heater / thermistor | HE GPIO23 (PWM 3B) / TH0 GPIO27 (ADC1)     |
| Bed heater / thermistor     | HB GPIO21 (PWM 2B) / THB GPIO26 (ADC0)     |
| Fans                        | FAN1 GPIO17 (PWM 0B), FAN2 GPIO18 (PWM 1A), FAN3 GPIO20 (PWM 2A, coolant) |
| Probe header (BLTouch)      | servo GPIO29 (PWM 6B), signal GPIO22       |
| Raspberry Pi header UART0   | TX GPIO0, RX GPIO1                         |
| RGB (WS2812) header         | GPIO24 (PWM 4A): the laser with `with-laser-or-spindle`, otherwise unused |

## Build and flash

Without a debug probe there are no defmt logs: the profiles are built without `with-defmt`. The
firmware reports through the G-code channels (`M115`, `M503`, `M119`, `M105`, `M114`, `M100`...).

**The very first time** (a board running another firmware, or a blank one), put it in BOOTSEL mode by
hand: hold BOOT, press and release RESET, wait a second, release BOOT (a `RPI-RP2` drive appears).
Then (`picotool` 2.x, `brew install picotool`):

```shell
cargo build --bin printhor --target thumbv6m-none-eabi --profile release-opt \
  --no-default-features --features skr_pico_v1_fdm
hwi-boards/printhor-hwi_rp_2040/flash-picotool.sh target/thumbv6m-none-eabi/release-opt/printhor
```

**From then on**, no button is needed: `flash-picotool.sh` asks the running printhor to reboot in
BOOTSEL mode through the USB reset interface, loads the ELF, verifies it and starts it. It is also
the cargo runner of the `skr_pico_v1` board, so `cargo run` builds, flashes and starts it:

```shell
RUSTFLAGS='--cfg board="skr_pico_v1"' cargo run --bin printhor --target thumbv6m-none-eabi \
  --profile release-opt --no-default-features --features skr_pico_v1_fdm
```

Other picotool commands on the running board: `picotool reboot -u -f --vid 0xc0de --pid 0xcafe`
(BOOTSEL mode) and `picotool reboot -f --vid 0xc0de --pid 0xcafe` (restart). In BOOTSEL mode,
`picotool reboot` starts the firmware again.

Avoid `picotool erase -r` on this board (picotool 2.2): the RP2040 ROM answered `unknown error` and
stopped answering any command until a RESET. To clear the settings, store the defaults (`M502`,
`M500`).

## Profiles

* `skr_pico_v1`: the motion stack (X, Y, Z and E, cartesian, chaining, arcs, Bézier curves) on
  core 1 (`with-motion-core`), the TMC2209 drivers, the BLTouch, the settings, USB and the Raspberry
  Pi UART.
* `skr_pico_v1_fdm`: `skr_pico_v1` plus the hot-end, the bed, the layer fan, the extra fan and the
  Marlin host protocol (`marlin-compat`).

Add `with-motion-core-xy-kinematics` for a Core-XY machine (Voron V0.2 defaults: 120 mm cube),
`with-pressure-advance` and `with-input-shaping` as on the other boards, and `motion-metrics`
(`M800`) / `mcu-bench` (`M801`) to measure. For a single core, comment out `with-motion-core` in the
`skr_pico_v1` profile of `printhor/Cargo.toml` (the profile selects the board, so it can not be
left out of the feature list).

## Configuration

Build-time variables (as the other boards: `[env]` of `.cargo/config.toml` or the environment).
Cargo does not rebuild on a change of these: touch `src/board_skr_pico/mod.rs` (or `device.rs` for
the directions), or use another target directory.

| Variable                                   | Default            | Meaning                                                         |
|--------------------------------------------|--------------------|-----------------------------------------------------------------|
| `INVERT_X_DIR`, `INVERT_Y_DIR`, `INVERT_Z_DIR`, `INVERT_E_DIR` | false, false, false, true | DIR polarity of each motor (as Marlin's)          |
| `Z_ENDSTOP_ON_PROBE_PORT`                  | true with `with-probe` | The Z end-stop is the probe signal (GPIO22) instead of Z-STOP (GPIO25) |
| `TRINAMIC_UART_BAUD_RATE`                  | 115200             | TMC2209 UART rate (the drivers detect it)                       |
| `STEP_PLANNER_CLOCK_FREQUENCY`             | 50000              | Step ticker (one step per tick and motor): 625 mm/s at 80 steps/mm |
| `MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY`   | 200                | Step window sampling                                            |
| `U_SEGMENT_QUEUE_SIZE`                     | 24                 | Step windows queued ahead of the ticker (120 ms at 200 Hz)      |
| `SERIAL_PORT1_BAUD_RATE`                   | 115200             | Raspberry Pi header UART                                        |
| `MACHINE_TYPE`                             | `SKR Pico`         | Machine name (M115)                                             |

The machine defaults (steps per mm, speeds, accelerations, jerk, volume, homing feed rates) are in
`src/board_skr_pico/mod.rs` and can be changed at run time (`M92`, `M203`, `M201`, `M205`, `M851`...)
and stored with `M500`.

**The settings are stored in the flash**: while a sector is erased and programmed (~50 ms, up to
~400 ms) the code can not run from it, so the interrupts are off: the steps and the USB stop meanwhile.
Store the settings (`M500`) with the machine idle, never during a job (as with Marlin's flash EEPROM
emulation). An unchanged `M500` does not write.

## Implementation notes

* **Clock**: 133 MHz (the highest at the nominal core voltage). The step ticker is the wrap
  interrupt of a PWM slice on core 1 (dual core, the default) or the SysTick of core 0 (single core),
  at the highest priority; the USB, UART and ADC interrupts are below it.
* **Soft float**: the compiler routines of `f32` are replaced by the optimized ones of the RP2040 ROM
  (`embassy-rp/intrinsics`): ~20-33% faster arithmetic, ~20% faster planning (`M801`, below).
* **TMC UART**: interrupt driven ring buffers (`BufferedUart`). The single-wire bus echoes the
  requests before the replies; the TMC datagram reader skips them, as on the SKR Mini E3. Without
  motor power the drivers do not answer and the firmware retries (`TMC drivers not configured`).
* **PWM**: the heaters and fans are separate PWM slices with a common frequency, exposed as one
  `Pwm` (embedded-hal 0.2) with a channel per output. The compare registers are double buffered: a
  duty change never truncates a pulse (BLTouch commands).
* **USB reset interface**: the vendor interface of the Pico SDK (class 0xFF, subclass 0, protocol 1).
  The reboot is performed 50 ms after accepting the request: with an immediate reboot (as the Pico
  SDK) `picotool` on macOS sometimes never returned.
* The USB device (`src/serial_usb.rs`) is the same on both boards.
* The USB serial number stays `printhor0`: picotool tracks a board by it, and the RP2040 ROM has its
  own (`E0C9125B0D9B`), so `picotool load -f` can not follow the board in one step; the flash script
  does it in two.
* **The step interrupt runs from RAM** (both boards): see below.

## Step interrupt in RAM

The RP2040 runs the code in flash through a 16 KB cache (XIP). Between two ticks the rest of the
firmware evicts the code of the step interrupt, and each missed 8-byte line was fetched again from
the QSPI flash: a few ticks of 20 µs took up to 57-77 µs. The interrupt now runs from RAM.

* **How**: the functions of the interrupt carry `#[link_section = ".data.ram_func"]`, the section
  embassy-rp uses for its own RAM code (the flash writes). cortex-m-rt copies every `.data.*`
  section to RAM at start-up, so neither a linker script nor a check of the image is needed: the
  attribute is on the function itself, and survives a rename or a move. The linker adds the veneers
  of the calls between the flash and the RAM.
  * In the firmware (`printhor`), written `#[cfg_attr(feature = "step-isr-in-ram", ...)]`: the
    feature is enabled by the RP2040 profiles only (`rp-2040`, `skr_pico_v1`). The STM32 boards
    build the same image as without the attribute.
  * In this crate (always an RP2040), written `#[unsafe(link_section = ".data.ram_func")]`.
* **What**: the handlers (SysTick, or the PWM wrap interrupt with `with-motion-core`, defined
  without `bind_interrupts!` so that it can carry the attribute), `do_tick`, the step plan executor,
  the step plans, the step actuator and its pins, the tool actions and the PWM: ~2 KB.
* **A new function called from the interrupt** needs the attribute too; without it, it still
  works, from the flash. Code of other crates can not carry it and stays in the flash, reached
  through a veneer: the critical section of embassy-rp, `Output::set_level`, the division and the
  copy of 4-byte blocks (per tick, ~200 bytes), and the wake of the stepper task and the PWM
  configuration (a few times per second). A tick that finds them evicted from the XIP cache pays
  their fetch from the flash, ~0.4 µs per missed 8-byte line.

Measured on the SKR Pico (2026-11-28, 50 kHz / 200 Hz, the workloads of
[SKR_PICO_perf.md](SKR_PICO_perf.md); the interrupt with `motion-metrics`):

| Single core | Flash | RAM |
|---|---|---|
| Step ticker interrupt, worst case (`long300` / `poly055` / `poly1` / `poly02`) | 57 / 70 / 77 / 76 µs | 15 / 22 / 19 / 19 µs |
| Step ticker load (`M801`, idle / 300 mm/s) | 11.2 % / 16.1 % | 12.9 % / 17.2 % |
| `poly055` / `poly1` / `poly02` job time | 3.25 / 1.75 / 3.43 s | 3.24 / 1.75 / 3.43 s |

With a single core the worst tick is 3-4 times shorter: a tick overruns its 20 µs period by 2 µs at
most. The throughput does not change. The code of the other crates that runs on every tick (the
critical section, the borrows, the pin writes) is still fetched from the flash, through a veneer:
~1.5 points of ticker load, and a few µs when it was evicted. An earlier version that also placed
that code in RAM (by name patterns in a linker script, harder to maintain) measured 11 µs at most
and the ticker load of the flash. With `with-motion-core`, see the dual core measurements below.

## Dual core (`with-motion-core`)

The default of the profiles since 2026-11-28 (`with-motion-core`, see [Profiles](#profiles) for a
single core): the motion runs on core 1, the rest on core 0.

* **Core 1**: the motion queue (the throughput slowdown, the corner projections and the look-ahead
  chaining), the stepper task (step windows, homing) and the step ticker interrupt; and the motion
  commands that compute their own start (`G2`/`G3`/`G5`, `G4`, `G10`/`G11`, `G28`, `G30`, `G92`, and
  the moves of a print job), awaited by core 0.
* **Core 0**: the USB and UART I/O, the G-code parsing, the construction of the moves of a host
  (`G0`/`G1`: the checks, the kinematics, the speed, acceleration and jerk limits and the rates), every
  other command, the heaters, the TMC drivers, the settings and the watchdog.
* **A host's moves are split between the cores** (`tasks::task_motion_core`): a host waits for the
  `ok` of each line, so core 0 builds a move, hands it to core 1 (an inbox of one move) and answers
  `ok`, and core 1 queues it while core 0 handles the next line. A move is committed when built (the
  last planned position advances then), so the next one is built from its end. One `ok` per line:
  core 1 queues as a blocking issuer (with the queue full it waits for a slot), and the full inbox
  holds the next `ok` back. Every other command first waits for the moves handed over to be queued,
  so the order of the effects does not change (`G90`/`G91`, `M204`, `M114`, `M400`, `M410`,
  `M112`...). The errors of a move (homing required, printer halted) are found on core 0, before its
  `ok`, as with a single core.
* The step ticker is the wrap interrupt of PWM slice 7 (no pins), enabled in the NVIC of core 1 only:
  it always steps on core 1, whatever core starts or stops it (the SysTick is private to each core).
* The controllers shared by both cores use critical section mutexes (an RP2040 spinlock): handing the
  tasks to core 1 requires `Send`, so the compiler rejects any single-core lock left.
* The watchdog, fed from core 0, is only fed while a heartbeat of core 1 advances: a stuck core 1
  resets the board. Storing the settings (M500) pauses core 1 while the flash is written, as before.

Measured on the bare board (2026-11-28, 50 kHz / 200 Hz, production builds; the time per move and the
interrupt with `motion-metrics`):

| | Single core | Dual core, planning on core 1 | Dual core, moves built on core 0 |
|---|---|---|---|
| Step ticker load on core 0 (idle / 300 mm/s) | 11.2 % / 16.1 % | 1.5 % / 1.5-6 % | 2.2 % / ~2-13 %¹ |
| `poly055` / `poly1` / `poly02` job time | 3.25 / 1.75 / 3.43 s | 3.28 / 1.75 / 3.48 s | 3.28 / 1.75 / 3.54 s |
| Moves arriving, `poly055` / `poly02` | 5.1 / 5.6 ms | 4.3 / 5.2 ms | 2.3 / 4.5 ms |
| Motion queue full (`poly055`) | never | 28 times | 195 times |
| Step ticker interrupt, worst case (curves) | 66-78 µs | 98-121 µs | 108-120 µs |

¹ Not the ticker (it is on core 1): the slowdown of `M801` on core 0 while cruising varies between runs.

* The curves of 0.55 and 1 mm chords are now bounded by the motion itself: the moves arrive twice as
  fast as they are executed, the queue stays full, and they run as fast as the acceleration, the jerk
  and the corners allow (no throughput slowdown). Their job times do not change: they were close to
  that bound with a single core.
* The curves of 0.2 mm chords are bounded by core 1: with the queue full, each look-ahead chaining
  run covers more moves (1.7 ms per move instead of 1.1), and core 1 also runs the ticker (~20 %) and
  the step windows. A cheaper chaining (or a shorter look-ahead) would raise that bound.
* Core 0 is mostly idle (~0.9 ms of parsing and checks per `G1`, plus its construction).
* The step ticker interrupt runs late more often than with a single core: core 0 holds the critical
  sections shared with it, and both cores share the 16 KB flash cache.

The measurements above had the step interrupt in flash. With the [step interrupt in
RAM](#step-interrupt-in-ram) (same day, production builds, three runs of the dual core):

| | Single core | Dual core, moves built on core 0 |
|---|---|---|
| Step ticker load on core 0 (idle / 300 mm/s) | 12.9 % / 17.2 % | 1.6 % / 1.6-10 %¹ |
| `poly055` / `poly1` / `poly02` job time | 3.24 / 1.75 / 3.43 s | 3.24 / 1.72 / 3.25-3.41 s |
| Step ticker interrupt, worst case (curves, `motion-metrics`) | 22 µs | 66 µs |
| Step ticker load on its core (curves, `motion-metrics`) | 13-14 % | 17-21 % (was 19-23 %) |

* The dense curves are as fast or slightly faster with two cores.
* The interrupt gains little on core 1: the code of the other crates it calls on every tick (the
  critical section, the borrows, the pin writes) is still fetched from the flash, which core 0 keeps
  evicting from the shared 16 KB cache. With that code in RAM too (the earlier linker script
  version) its load was 12-13 %, its worst case 55 µs, and `poly02` took 2.95-3.26 s.
* The interrupt still runs late on core 1 at times: also waiting for a critical section held by
  core 0 (the critical section is a spinlock shared by both cores).

Verified on the board: moves, homing (`G28`), probing (`G30`), `M500` with core 1 running, the reset
interface; the order of a `G91`/`G90` change between moves, one `ok` per line over 300 streamed moves,
the error of a move while halted (before its `ok`), and `M410` discarding the moves handed over.

## Performance

The interpolation and sampling defaults (50 kHz / 200 Hz, 24 windows of step queue) are the optimum
measured on the board with a single core: see [SKR_PICO_perf.md](SKR_PICO_perf.md) (benchmark of
2026-11-27, with the other profiles: high jerk 50 kHz / 250 Hz, finer step timing 100 kHz / 200 Hz,
low CPU 40 kHz). In short: the step ticker costs ~2.2 µs per tick (11 % of a core at 50 kHz), a step
window ~0.28 ms, and the dense curves are bounded by the work per move (~5.5 ms: 0.2 mm segments at
~40 mm/s, 0.55 mm at ~100 mm/s, 1.3-2 times the SKR Mini E3), without ticker stalls. The ROM float
routines (`embassy-rp/intrinsics`) make the arithmetic 20-33 % faster: f32 add 1039 / 1296 ns, mul
996 / 1487 ns, div 1496 / 2008 ns (`M801`, ROM / compiler routines).

Since the step interrupt runs from RAM, no tick takes longer than 15-22 µs on a single core (it was
up to 57-77 µs from the flash). The dual core (the default) takes the ticker off core 0 and runs the
0.2 mm curves as fast or slightly faster (`poly02` 3.25-3.41 s against 3.43 s), with ticks of up to
~66 µs: see [Dual core](#dual-core-with-motion-core).

## Open points

* Not yet validated with motor power, motors, heaters or a probe: the TMC2209 UART (configuration
  and read back), the step/direction polarities, homing, the heater control and the BLTouch.
* With the dual core (the default), a few step ticker interrupts take up to ~66 µs (`M800` isr max)
  for a 20 µs tick: the code of other crates fetched from the flash and the critical sections of
  core 0 (see the dual core measurements). With a single core the worst case is 15-22 µs.
* The frequencies were optimized on a single core (2026-11-27). On the dual core the ticker and the
  step windows run on core 1 with the chaining, so the optimum may differ; not measured yet.
* No logs: defmt needs a debug probe.
