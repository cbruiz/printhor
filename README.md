![Minimum Rust: 1.99](https://img.shields.io/badge/Minimum%20Rust%20Version-1.99-green.svg)
[![crates.io](https://img.shields.io/crates/v/prinThor.svg)](https://crates.io/crates/prinThor)
![CI](https://github.com/cbruiz/printhor/actions/workflows/rust.yml/badge.svg)
[![Printhor Studio](https://img.shields.io/badge/Printhor%20Studio-open-blue.svg)](https://cbruiz.github.io/printhor/studio/)
[![Coverage Status](https://coveralls.io/repos/github/cbruiz/printhor/badge.svg?branch=main)](https://coveralls.io/github/cbruiz/printhor?branch=main)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
![Discord Shield](https://discordapp.com/api/guilds/1169965662618259456/widget.png?style=shield)

<h3>Printhor: The highly reliable but not necessarily functional 3D printer and robotics firmware</h3>

<h5><p align="center"><i>If you are using this product or like the project, please <a href="https://github.com/cbruiz/printhor/stargazers">★</a> this repository to show your support! 🤩</i></p></h5>

# Overview

Printhor is a generic and hardware-agnostic (firmware) framework for FDM printers, CNC machines, engravers and robots, implemented in Rust.

Basically, it's a GCode interpreter capable of processing a stream of GCodes (position and control orders), scheduling them, computing a motion profile on the fly and finally performing the hardware level instructions (step pulses, PWM signals, ... or even data frames broadcast to a dedicated breakout board) in real time.

There are many production-grade firmwares in the community, like grbl, Marlin, RepRapFirmware, etc. Each one has its own approach and guidelines.
This one aims to provide a research environment, not strictly meant for production, but a reliable platform with the following goals:
* Robustness.
* Numerical stability.
* Efficient use of resources and close-to-preemptive multitasking.
  * Leverage async multitasking.
  * Keep busy waits to a minimum.
  * Leverage DMA transfers as much as possible.
  * Leverage the FPU when present.
* Simplicity.
* Clarity and readability.

This means that the main short-term goal is not to develop a production firmware for end users, but to provide an environment in which anyone can test and experiment with any concrete approach, to feed the community with good quality, state-of-the-art or innovative feature increments.

**[Printhor Studio](https://cbruiz.github.io/printhor/studio/)** (Incubation) is a web app to configure, build and flash the firmware for your board: pick the board, the machine and its features, tune the parameters, and build it on your computer with a small local helper. See [printhor-studio/README.md](printhor-studio/README.md).

**[Printhor Studio Beta](https://cbruiz.github.io/printhor/studio/beta)** (Incubation) is a web app to configure, build and flash the firmware for your board: pick the board, the machine and its features, tune the parameters, and build it on your computer with a small local helper. See [printhor-studio/README.md](printhor-studio/README.md).

## Documentation (work in progress)

[Documentation and guides](doc/README.md)

## Features
* "Clean" hardware abstraction.
* Vector geometry and linear algebra for kinematics
  * Smooth, jerk limited motion plan: a hybrid profile that runs each move as a "Trajectory with Double S Velocity Profile" [1] (seven phases, time-optimal) or, when the look-ahead carries an acceleration through the junctions, as a quintic Hermite velocity blend. The acceleration is continuous (C¹ with the default jerk shape) along the whole path. Explained at [doc/MOTION_PROFILE.md](doc/MOTION_PROFILE.md) and [Plan implementation](printhor/src/bin/motion/motion_profile_traits.rs), and visually in [Printhor motion plan. A simplified overview of the velocity integration](https://www.geogebra.org/m/hwpnmhcu) (GeoGebra).
    
    "[1] Biagiotti, L., Melchiorri, C.: Trajectory Planning for Automatic Machines and Robots. Springer, Heidelberg (2008). [DOI:10.1007/978-3-540-85629-0](https://doi.org/10.1007/978-3-540-85629-0)"
  * High precision and deterministic kinematics and computations with configurable resolution: 32-bit or 64-bit floating point, or 64-bit (Q31.32) or 128-bit fixed point (`float-point-f32-impl`, `float-point-f64-impl`, `fixed-point-i64-impl`, `fixed-point-128-impl`). On a Cortex-M0+ (SKR Mini E3 V3, RP2040), 32-bit floating point can also run on the hand-written routines of [Qfplib-M0](printhor-qfplib/README.md) (`float-point-f32-qfplib-impl`, GPL v2). Briefly explained at [Stepper Task](printhor/src/bin/tasks/task_stepper.rs).
  * Simple and efficient cornering algorithm based on pure linear algebra: the junction speed is limited by the projection of the directions and by the largest velocity jump of the corner (`M205 X`). Foundation implicitly explained at [Printhor naïve cornering algorithm](https://www.geogebra.org/m/ft8svrwd) (GeoGebra).
* Precise thermal control plan with PID and its autotune. Briefly explained at [Temperature Task](printhor/src/bin/tasks/task_temperature.rs).
* Simple, secure and efficient resource and peripherals sharing.
* Clean and simple async tasks coordination/intercommunication with event based primitives.
* Highly customizable behavior: cargo features, build-time parameters and [Printhor Studio](printhor-studio/README.md).
* Low-level action distribution leveraging dedicated breakout boards (`with-motion-broadcast`: a PCA9685 servo driver over I2C).
* Wide GCode standard coverage, with Marlin (`marlin-compat`) and GRBL (`grbl-compat`) host compatibility.
* Native simulation for development and benchmarking.
* Many others coming.

## Overall status

| Feature | Status | Notes |
|---|---|---|
| Native simulation | Functional | Mocked peripherals; GCode prompt on the standard input (serial port 1), the USB port as a Unix socket (`/tmp/printhor.sock`); integration tests |
| I/O (serial, USB, SD card) | Functional | Host line-number protocol (`N`/`M110`); SD listing and print jobs |
| GCode parsing | Functional | See [GCode compliance](#gcode-compliance) for the codes actually supported |
| State and logic | Functional | Event bus, print job control (pause/resume/abort), alarms (`M112`/`M999`). A start-up that fails (e.g. a task that cannot be spawned) is unrecoverable: the firmware starts what it can, shows it on the display (`M117`) and refuses every command with its cause but the reset (`M79`) |
| Motion planner | Functional | Hybrid profile (double S, jerk-limited, or quintic blend), look-ahead chaining with continuous acceleration across the junctions, quick stop (`M410`), soft end-stops (`M211`). The position of the motors is derived from their step count (no floating point accumulation along a job). Junctions limited by the velocity jump only, without the corner projection, for moves that sample a joint trajectory (`with-joint-space-corners`, always on with the anthropomorphic kinematics). See [doc/MOTION_PROFILE.md](doc/MOTION_PROFILE.md) |
| Feed rate / flow overrides | Functional | `M220` (with `B`/`R` backup/restore) and `M221`, Marlin semantics; not applied to the firmware retraction |
| Arcs (`G2`/`G3`) and Bézier splines (`G5`) | Functional | `with-arcs` / `with-beziers` features, segmented into linear moves of up to 1 mm within `ARC_CHORD_TOLERANCE_STEPS` of the curve, a default of each board: 0.2 XY step (the path within one step), 1 step on the boards without FPU whose planner cannot keep up with arc-fitted G-code (SKR Mini E3 V3, MKS Robin Nano V1.2: ~2.2 times fewer moves on small radii) |
| Kinematics | Functional | Cartesian, Core-XY, anthropomorphic; Delta is TODO (only a stub) |
| Homing | Functional | Abortable with `M410`/`M112`; home offsets (`M206`) |
| Thermal control | Functional | PID, autotune (`M303`, see [doc/PID_AUTOTUNE.md](doc/PID_AUTOTUNE.md)), thermal runaway / sensor fault protection, thermistor readout (`M802`) |
| Trinamic drivers | Functional | TMC2209 over UART (`with-trinamic`; bit-banged on the MKS Robin Nano V3.1). Configured whenever they are powered (micro-steps, interpolation, run and hold current), the configuration read back to verify it; a periodic health check while the machine is idle (the motion waits for healthy drivers); run current with `M907`; micro-step counters with `M122` (a check of lost steps) |
| Firmware retraction | Testing | `with-firmware-retraction` (on in the FDM profiles): `G10`/`G11` with the length, speed and Z lift of `M207`/`M208` (stored by `M500`; build defaults `DEFAULT_RETRACT_*`, `DEFAULT_RECOVER_*`). `G11` recovers what `G10` took, as Marlin. Calibrated with the retraction test of Printhor Studio |
| Input shaping | Functional | `with-input-shaping` feature (off by default; no code without it), `M593`: ZV, EI, MZV or ZVD shapers on X and Y, step-exact, the shaped motion completed at the stops. `s_plot` shows its effect (residual ringing of a modeled frame). See [doc/INPUT_SHAPING.md](doc/INPUT_SHAPING.md) |
| Pressure advance | Functional | `with-pressure-advance` feature (off by default), `M900 K` (and `M572 S`, as RepRapFirmware and Prusa; 0.5 s by default): the extruder leads by `K` times its speed, junction mismatches (an extrusion starting after a travel, a width change) built in two sampling windows at the start of the move, lead released at the stops; step-exact. `K` is synchronized with the motion (each move takes the one in effect when planned). See [doc/PRESSURE_ADVANCE.md](doc/PRESSURE_ADVANCE.md) |
| Volumetric extrusion | Functional | `with-volumetric-extrusion` feature (on by default in the FDM profiles and in Printhor Studio, which can switch it off), `M200`: E words are volumes (mm³) from the boot with a 1.75 mm filament, as Marlin with `VOLUMETRIC_DEFAULT_ON`. Switch it off (or send `M200 S0`) for G-code in filament lengths that does not disable it (Cura, PrusaSlicer by default): it would extrude 42% of its plastic |
| Settings persistence | Functional | `M500`/`M501` (`with-eeprom`), `M502`/`M503` |
| Probing | Functional | `G30` single probe, probe offset (`M851`), deploy/stow (`M401`/`M402`, servo `M280`), sled dock/undock (`G31`/`G32`) |
| Laser/CNC | Functional | `with-laser-or-spindle` (laser PWM on the SKR Mini E3 V3 (Neopixel1 header, PA8), the SKR Pico (RGB header, GPIO24), the Nucleo CNC hat, the MKS Robin Nano V3.1 (BLTouch header signal, PA8) and the simulator). `M3` constant power, off during the rapids (`G0`) and the homing (as GRBL's laser mode); `M4` dynamic power, scaled by the speed relative to the programmed `F` (constant energy per unit of length); `M5` off. Queued with the motion and switched by the step ISR exactly at the junction, without breaking the chaining; off on `M410`/`M112`, never on in dry run. A spindle shares the same PWM (no direction nor RPM control); `M7`/`M8`/`M9` switch the coolant output with `with-coolant` (off by default; the state only without it). With input shaping, the tool actions (and the `M4` power) are delayed by the lag of the shaped motion, so they follow the head. On an FDM machine, the laser or spindle is a second kind of tool: `T<NUM_EXTRUDERS>` (`T1` with one extruder) selects it and the G-code positions become those of its tip, offset from the probe or the nozzle by `M218` |
| Display (serial TFT) | Functional | BTT TFT (e.g. TFT35) on the display UART with `marlin-compat`: `M115` capabilities, `M503 S0`, `M211`, `M220`/`M221`, `M117` as a status notification. |
| Instrumentation | Functional | Motion execution metrics (`M800`, `motion-metrics`), MCU operation benchmark (`M801`, `mcu-bench`) |
| Bed leveling | Functional | Bilinear mesh (`with-mesh-leveling`): `G29` probes a grid, `M420` applies it (fade height, report, `M500`); the moves are split only where the bed is not a plane. See [MESH_LEVELING.md](doc/MESH_LEVELING.md) |
| Multiple extruders and tool change | Incubation | `NUM_EXTRUDERS` (a build-time parameter, 1 by default; more than one sets `cfg(multi_extruder)`, so that with one nothing of it is compiled): an E motor and a hot-end each, `T<n>` selects the one that extrudes (after the queued moves). The step pin of the selected motor is swapped in, so the step pulses cost the same as with one. `M104`/`M109` `T`, `M301` `E`, `M303 E<n>`, `M105` `T0:`/`T1:`... The position, the flow (`M221`), the pressure advance and the firmware retraction are shared by every extruder; the nozzle offsets are the slicer's. On the MKS Robin Nano V3.1 (2: E1, HE1 + TH2, instead of the chamber or the coolant) and the native simulator (4) |
| Hardware step engine | Incubation | `step-engine-dma` (off by default): the step pulses are rendered ahead of time and played by timers fed by DMA, instead of a step interrupt per tick. SKR Mini E3 V3: a stream per motor on free-running timers (Z by interrupt; serial port 1 is not available with it, nor the probe together with the coolant: its servo takes their timer); MKS Robin Nano V3.1: a train of entries written through BSRR. The homing still runs on the step interrupt |
| Motion on a core of its own | Incubation | `with-motion-core` (default on the SKR Pico V1): the motion planning and the stepping run on the RP2040's second core, the rest of the firmware on the first one. Also on the native simulator (a thread), where the integration scenarios cover it |
| Heated chamber | Incubation | `with-chamber`: a heater and a thermistor for the air of the enclosure, with the same PID, protections and autotune as the bed. `M141`/`M191` (set, wait), `M105` reports `C:`, `M303 E-2`, `M309` (PID, stored by `M500`). On the native simulator and the MKS Robin Nano V3.1 (HE1 + TH2) |

Assuming the following maturity convention:
 TODO -> Draft -> Incubation -> Testing -> Functional -> Done

# Help wanted
If you are interested in this project and want to collaborate, you are welcome.
A Discord server has been created for informal discussions. Otherwise, GitHub Issues and Pull Requests are preferred.  
[![Discord Banner 4](https://discordapp.com/api/guilds/1169965662618259456/widget.png?style=banner4)](https://discord.gg/VSag6T4KS6)

# Compiling

## Fast track

[![Open in GitHub Codespaces](https://github.com/codespaces/badge.svg)](https://codespaces.new/cbruiz/printhor?quickstart=1)

A ready-to-use environment in the browser (`.devcontainer/devcontainer.json`): the Rust toolchain
of `rust-toolchain.toml` with the embedded targets, the submodules and gnuplot. Then, for example,
`RUST_LOG=info cargo run --bin printhor` (the native simulator).

## Step by step

### Checkout

```shell
git clone https://github.com/cbruiz/printhor
cd printhor
git submodule update --init --recursive
```

### Build

The minimal toolset required to build and run is:
* Rust, to compile.
* cargo-binutils, to produce the binary image that you can flash via SD card as usual.
* __[Optionally]__ probe-rs, if you are willing to use an SWD/J-Link debug probe (https://probe.rs)
* __[Optionally]__ cargo-bloat and `cargo size` (from cargo-binutils) are great to analyze the code size.
* __[Optionally]__ A Rust IDE, like [Jetbrains IDE suite](https://www.jetbrains.com/) (IntelliJ, CLion or RustRover) (recommended), Visual Studio Code (also fine), or others

### Prerequisites: Rust and toolchain

This crate requires **Rust >= 1.99**, on the stable channel (selected by `rust-toolchain.toml`).

For official guide, please see https://www.rust-lang.org/tools/install

However, if your OS is Unix-based:
```shell
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh
rustup update
```

For microcontrollers (STM32 and RP2040), the target toolchains and cargo-binutils are also needed:

```shell
rustup target add thumbv7em-none-eabihf  # STM32F4/L4 (MKS Robin Nano V3.1, Nucleo-64)
rustup target add thumbv7m-none-eabi     # STM32F103 (MKS Robin Nano V1.2)
rustup target add thumbv6m-none-eabi     # STM32G0 (SKR Mini E3 V3) and RP2040
rustup component add llvm-tools
cargo install cargo-binutils
```

Optionally, for flashing and debugging bare-metal microcontrollers with a debug probe (the runner configured in `.cargo/config.toml`):

```shell
cargo install probe-rs-tools --locked
```

The RP2040 boards are flashed through USB, without a probe: [picotool](https://github.com/raspberrypi/picotool)
(see [hwi-boards/printhor-hwi_rp_2040/README.md](hwi-boards/printhor-hwi_rp_2040/README.md#build-and-flash)).

## Prebuilt firmwares

The [Firmwares workflow](.github/workflows/firmwares.yml) builds the machines described in
[firmwares/](firmwares/README.md) on the `dev`, `beta` and `release` branches and publishes them to
the `firmware-builds` branch, where Printhor Studio offers them ("Use a prebuilt firmware").

## Native simulator backend

The framework with a set of mocked peripherals (most of them without any logic).
It provides a command-line GCode prompt on the standard input (serial port 1); the USB serial port
is the Unix socket `/tmp/printhor.sock`.

__Note__: The native simulator enables the `with-sd-card` feature by default, which needs the SD card image `data/sdcard.img` (another image can be set with the `PRINTHOR_SDCARD_IMG` environment variable).

```shell
RUST_LOG=info cargo run --bin printhor
```

The default machine is a cartesian CNC (`cartessian-cnc`). Another machine profile is chosen with
the features, e.g. an FDM printer:

```shell
RUST_LOG=info cargo run --bin printhor --no-default-features --features native,cartessian-fdm
```

### Integration tests

The integration scenarios (about 55: motion, homing, probing, heaters, SD card and print jobs,
settings, the host protocol over the serial ports...) run on the native simulator with the mocked
peripherals. The whole suite runs under `cargo test` (the host protocol scenarios only exist in the
test build), for the machine profile of the features (several minutes: run it in the background):

```shell
RUST_LOG=info cargo test --bin printhor --features integration-test integration
RUST_LOG=info cargo test --bin printhor --features core-xy-fdm,integration-test integration
```

`cargo run --features integration-test --bin printhor` runs the scenarios that do not need the
test build. `run_all_tests.sh` runs every test with code coverage (cargo-llvm-cov, lcov) for each
precision, kinematics and machine profile, as the CI does.

Testing with a GCode sender through socat:

```shell
RUST_LOG=info cargo build --bin printhor
socat pty,link=printhor,rawer EXEC:target/debug/printhor,pty,rawer
```

## Supported boards and specific instructions

| Board                                                                                             | Status            |
|---------------------------------------------------------------------------------------------------|-------------------|
| [SKR Mini E3 V3.0](hwi-boards/printhor-hwi_skr_mini_e3/README.md)                                 | Functional        |
| [SKR Pico V1](hwi-boards/printhor-hwi_rp_2040/README.md)                                      | Incubation        |
| [MKS Robin Nano v3.1](hwi-boards/printhor-hwi_mks_robin_nano/README.md)                           | Testing           |
| [MKS Robin Nano v1.2](hwi-boards/printhor-hwi_mks_robin_nano/README.md#mks-robin-nano-v12)        | Testing        |
| [Nucleo-f410rb + Arduino CNC Hat v3](hwi-boards/printhor-hwi_nucleo_64_arduino_cnc_hat/README.md) | Functional        |
| [Nucleo-l476rg + Arduino CNC Hat v3](hwi-boards/printhor-hwi_nucleo_64_arduino_cnc_hat/README.md) | Functional        |
| [Raspberry Pi Pico (RP2040)](hwi-boards/printhor-hwi_rp_2040/README.md)                           | Draft             |
| [BTT SKR Pico V1.0 (RP2040)](hwi-boards/printhor-hwi_rp_2040/README.md#btt-skr-pico-v10)          | Incubation        |
| [ESP32-S3-WROOM](hwi-boards/printhor-hwi_esp32/README.md)                                         | Naïve Skeleton    |


## Extra utilities

Stand-alone std binaries that run a GCode job through the motion pipeline of the firmware (the
planner, the look-ahead chaining and the sampling of each profile into step windows) and plot it
with gnuplot (PDF and CSV files, and a window unless `<TOOL>_NO_SHOW` is set).

`s_plot`, the motion plan playground:

```shell
cargo run --profile release --bin s_plot --features s-plot-bin
```

The job is `S_PLOT_GCODE` (by default `pen-test.gcode`). It writes:
* `plot.pdf`: the profile along the path (position, velocity, acceleration), with the segment ends
  and the profile phases.
* `plot_axes.pdf`: the motion in the machine axes: position; velocity and the speed |v|;
  acceleration and |dv/dt|; the spectrum of the acceleration the motors follow, against the
  resonance band of the frame (`S_PLOT_RES_BAND`); the ringing of the head on a modeled frame
  (`S_PLOT_VIBRATION`, 40 Hz and 0.15 by default) and around the strongest corner.
* `s_plot.csv`, `s_plot_axes.csv` and `s_plot_vibration.csv`, the data.

With `with-input-shaping`, the job runs twice, without input shaping and with a shaper tuned from
the ringing of the first run (or `S_PLOT_SHAPER=<type>,<Hz>,<damping>`): the files are suffixed
`-without-shaping` and `-with-input-shaping`, and the second one adds the vibration the shaper
leaves at each frequency. See [doc/INPUT_SHAPING.md](doc/INPUT_SHAPING.md).

`laser_plot` checks a laser engraving before engraving it: the energy every millimeter of the path
receives, with `M4` (dynamic power) and `M3` (constant power). `milling_plot` checks a milling job:
the chip load of every tooth of the tool along the path, with `M4` (spindle speed following the
motion) and `M3` (constant speed), the inertia of the spindle included. Each one draws the object
colored by the deviation from the programmed value, and its time plots (`laser_plot*-<mode>.pdf`,
`milling_plot*-<mode>.pdf` and their CSV files). Their options are documented at the top of
[laser_plot.rs](printhor/src/bin/laser_plot.rs) and [milling_plot.rs](printhor/src/bin/milling_plot.rs).

```shell
cargo run --profile release --bin laser_plot --features laser-plot-bin
cargo run --profile release --bin milling_plot --features milling-plot-bin
```

### Example output of `s_plot` (the machine axes, with input shaping):
As Image:
![alt text](printhor/img/motion_plan.png "Motion Plan")

As Vector:

<object data="printhor/img/motion_plan.pdf" type="application/pdf" width="700px" height="700px">
  <embed src="printhor/img/motion_plan.pdf">
    <p style="text-align: center;">This browser does not support PDFs. Please <a href="printhor/img/motion_plan.pdf">Download the PDF</a> to view it</p>
</object>

### Example output with the deprecated plotting style:
![alt text](printhor/img/motion_plan_old.png "Motion Plan")

This plot was self-explanatory, but it has been deprecated in favor of the previous one.
We are keeping it because it is clear and useful for a high level understanding.

# TODO
- [x] Code productivization. Mostly based on https://dl.acm.org/doi/pdf/10.1145/3519941.3535075 and https://jamesmunns.com/blog/fmt-unreasonably-expensive/ (this is a continuously ongoing activity):
  - [x] Code size reduction (ongoing: `release-opt` profile, no heap formatting in the reports, see [Controlling the code size](#controlling-the-code-size)) (this is a continuously ongoing activity).
  - Remove unwrap/panic calls.
    - [x] In the firmware core (`printhor`, `printhor-hwa-common`, `printhor-hwa-utils`): none left outside the tests.
    - [ ] In the board crates: the hardware initialization (`expect`/`panic!` when a peripheral can not be set up), the `todo!()` of the boilerplate and ESP32 skeletons and the heater constants of the Raspberry Pi Pico draft.
  - [x] Remove trivial/redundant computation __but not compromising readability__.
- [ ] I/O control
  - [ ] xonxoff
- [ ] Binary uploads
- [ ] exFAT support would be great (FAT with long file names is supported).
- [ ] MultiExtruder / tool change
- [ ] Whatever you propose: just create an issue in github (https://github.com/cbruiz/printhor/issues). We'll see

# Customization

A firmware is configured at build time, in three layers:
* Cargo features: a board (`skr_mini_e3_v3`, `mks_robin_nano_v3_1`, `nucleo64-l476rg`, `skr_pico_v1`...),
  a machine profile (`cartessian-fdm`, `cartessian-cnc`, `core-xy-fdm`, `core-xy-cnc`,
  `anthropomorphic-quad-robot`) and the optional features (hotend, hotbed, fans, SD card, probe,
  input shaping...). Board profiles (`<board>_base`, `<board>_fdm`) bundle the usual ones. They are
  documented in `printhor/Cargo.toml`.
* Build-time parameters, read from environment variables (`.cargo/config.toml` `[env]`, or the
  command line): thermistors, motor directions and end-stop polarities, homing (end-stop side, bumps,
  travel), the step and sampling frequencies, queue sizes, serial baud rates, the Trinamic drivers,
  the defaults of input shaping and pressure advance... Cargo does not track them: after changing
  one, touch the source that reads it (or use another `--target-dir`).
* [Printhor Studio](printhor-studio/README.md) puts both together: it picks the board, the machine
  and its features, edits the parameters (with the flash and RAM each option costs) and builds and
  flashes the firmware on your computer.

In order to change pins, writing/adapting some code is required, as of now.
Because of that limitation (strict typing makes it hard to tackle in Rust), a clean code organization is crucial, so that slight customizations are straightforward to make by editing the code.

# Architecture

Printhor is composed of the following architectural blocks:
* embassy-rs, as the hardware and async foundation https://github.com/embassy-rs/embassy (its crates.io releases)
* async-gcode, as the core of the GCode interpretation: a fork (https://github.com/cbruiz/async-gcode, the `libs/async-gcode` submodule) of https://github.com/ithinuel/async-gcode
* printhor (within the project), the firmware: motion planning, GCode processing, tasks and instrumentation
* printhor-hwa-common (within the project), as the hardware abstraction layer contract and common machinery: kinematics, math primitives, event buses
* printhor-hwa-common-macros (within the project), its procedural macros
* printhor-hwa-utils (within the project), with the mutex strategies and other utilities shared by the HWA and HWI crates
* printhor-studio (within the project, a workspace of its own), the configurator: a web app (Rust and WebAssembly) and its local build helper
* A set of crates (within the project), one for each hardware/board (`printhor-hwi_boilerplate` is the template of a new one). Currently:
  * printhor-hwi_native : The native simulator.
  * printhor-hwi_skr_mini_e3 : A BigTreeTech SKR Mini E3 V3.0 (See [datasheets/SKR_MINI_E3-V3.0](datasheets/SKR_MINI_E3-V3.0)).
  * printhor-hwi_rp_2040 : Some RPI families (See [RP2040 datasheet](datasheets/RP2040/rp2040-datasheet.pdf)).
  * printhor-hwi_mks_robin_nano : A MKS Robin Nano V3.1 (See [datasheets/MKS-ROBIN-NANO-V3.1](datasheets/MKS-ROBIN-NANO-V3.1)) and V1.2 (STM32F103VET6).
  * printhor-hwi_nucleo_64_arduino_cnc_hat : A Nucleo-64 development board (currently L476RG or F410RB) with Arduino CNC Shield v3.x (See [datasheets/NUCLEO-L476RG](datasheets/NUCLEO-L476RG) and [datasheets/NUCLEO-F410RB](datasheets/NUCLEO-F410RB)).
  * printhor-hwi_rp_2040 : RP2040 boards: a Raspberry Pi Pico (draft) and the BigTreeTech SKR Pico V1.0 (See [datasheets/RP2040](datasheets/RP2040)).
  * printhor-hwi_esp32 : An ESP32-S3-WROOM board (skeleton).

In general, traits are intentionally avoided in the HWI layer when not strictly required, in favor of defining a more decoupled and easy to evolve interface based on:
* type aliases
* module exports

# Similar, related software and shout-outs

* https://embassy.dev/ Rust Embassy; The next-generation framework for embedded applications. The most important and core framework, forming the pillars of this project.
* https://github.com/ithinuel/async-gcode This powerful GCode implementation is a fundamental piece of this project.
* https://github.com/nviennot/turbo-resin The same idea as Printhor, but focused on resin printers. The project that inspired and motivated this one.
* https://github.com/marcbone/s_curve Much appreciated know-how. The current motion profile is based on this work, but it was heavily reinterpreted to make this project work. The book referenced by the author of s_curve is a key reading for the goals of the motion plan. Nevertheless, our implementation is still too immature/unproven to ask for a merge.

# GCode compliance

This list reflects the codes the firmware actually parses and executes (`printhor/src/bin/processing`).
Codes are only available when the listed cargo feature is enabled.

Status:
* DONE: Implemented
* DONE*: Implemented with limitations
* Accepted: Acknowledged with `ok`. Only the default/only supported mode exists
* Accepted, no effect: Acknowledged with `ok` for compatibility with slicers, but does nothing yet

Any other code is rejected with an error (not implemented), also when it belongs to a feature that is
not enabled (e.g. `M109` without `with-hot-end`): the command never waits for something that can not
happen, so every feature combination keeps progressing. In a print job, such lines are reported and
skipped. A real fault of a supported command (e.g. a heater safeguard) raises the alarm state instead,
recoverable with `M999`.

| Code | Feature | Description | Status |
|---|---|---|---|
| G | * | List the supported G-codes | DONE |
| G0 | `with-motion` | Rapid move (`X Y Z F`) | DONE |
| G1 | `with-motion` | Linear move (`X Y Z E F`) | DONE |
| G2 / G3 | `with-arcs` | Arc move CW / CCW in the selected plane (`G17` XY: `I J` center offset; `G18` ZX: `K I`; `G19` YZ: `J K`; or `R` radius), clockwise as seen from the positive end of the axis normal to the plane; helical with the normal axis (`Z`, `Y` or `X`) | DONE |
| G4 | `with-motion` | Dwell (`P` ms / `S` s) | DONE |
| G5 | `with-beziers` | Cubic Bézier spline in the XY plane (`I J` = 1st control point relative to the start, `P Q` = 2nd control point relative to the end). Both pairs are required. Only with `G17` (rejected in `G18`/`G19`, as LinuxCNC) | DONE |
| G10 / G11 | `with-firmware-retraction` | Firmware retract / recover: `G10` retracts the filament `M207 S` at `M207 F` and lifts Z `M207 Z`; `G11` gives back what `G10` took (length and lift, even if `M207` changed meanwhile, as Marlin) plus `M208 S`, at `M208 F`. A `G10` while retracted (or a `G11` while not) does nothing. Not scaled by `M220`/`M221`; a filament length in volumetric mode too. Without the feature: accepted without effect | DONE |
| G17 / G18 / G19 | `with-motion` | Plane of the arcs: XY (the default), ZX, YZ. Modal, read when an arc is planned. `G18`/`G19` need a Z axis | DONE |
| G21 | `with-motion` | Millimeter units (the only unit supported) | Accepted |
| G28 | `with-homing` | Homing (`with-homing` brings `with-endstops`; without them the boards neither take nor read the end-stop pins, and `G28` is not implemented). Z0 is the plane where the Z end-stop (or probe) triggers, the bed; the homing ends 10 mm above it, so `M114` reports `Z:10` (as Marlin's `Z_AFTER_HOMING`), Z sampled with the probe over the bed center (Marlin's `Z_SAFE_HOMING`); then X and Y park at the start of their travel (a corner, out of the way: a planned move at the default travel speed, queued behind the homing; `G28` is answered when the homing ends, `M400` waits for the park). Some axes only (Marlin's semantics: `G28 X Y`, the words are flags): Z is raised first (to 10 mm above the bed when known, never lower), the given X/Y axes are homed and parked (left at their end-stops while Z is unknown); `G28 Z` (X and Y known, otherwise `Home XY first`) or `G28 X Y Z` end as the full homing. Moves need every axis homed. Home offsets (`M206`) apply. Abortable with `M410`/`M112` | DONE |
| G29 | `with-mesh-leveling` | Probes the bed mesh: `MESH_LEVELING_POINTS_X` × `_Y` points (3×3 by default) over the travel within `MESH_LEVELING_INSET_MM` where the probe can go, each one as `G30` (`Bed X: Y: Z:`), then applies it, parks the head at the start of the X/Y travel (as `G28`) and reports it as `M420 V`. Requires homing. The mesh is not applied while probing (`G29`, `G30`). Without the feature: accepted, no effect | DONE |
| G29.1 / G29.2 | `with-motion` | Bed leveling | Accepted, no effect |
| G30 | `with-probe + with-z-axis` (the probe brings the homing) | Single Z probe at the current position, or at `X Y` (absolute, where the probe goes: the nozzle goes there minus the probe offset). Waits for the queued moves, requires homing. As the Z sample of the homing: raises Z 10 mm (before the travel, at the default travel speed, and the probe deploy), deploys the probe, lowers Z until it triggers (fast, then the fine approach; down to the homing trigger plane plus 5 mm), stows it and leaves Z 10 mm above where it triggered. Answers `Bed X: <x> Y: <y> Z: <z>` (nozzle Z at the trigger plus the probe Z offset, in the M114 coordinates: a flat bed probes at `Z: 0.00`). Not triggering raises the alarm (`Error:Probing failed`, recoverable with `M999` and `G28`) | DONE |
| G31 / G32 | `with-probe` | Dock / undock the probe sled | DONE |
| G80 | * | Cancel canned cycle | Accepted |
| G90 / G91 | `with-motion` | Absolute / relative positioning | DONE |
| G92 | `with-motion` | Set position. Also declares the position as known (manual homing) | DONE |
| G94 | `with-motion` | Units per minute feed rate mode (the only mode supported) | DONE, no effect, as it is default  |
| M | * | List the supported M-codes | DONE |
| M2 | `with-sd-card + with-print-job` | Program end: ends the print job | DONE |
| M3 / M4 / M5 | * | Laser (or spindle, same PWM) on / off, `S` 0-255 (full power by default). `M3`: constant power, off during `G0` and homing; `M4`: dynamic power (scaled by the speed relative to `F`). Queued with the motion. They drive the output with `with-laser-or-spindle`; without it, accepted without effect | DONE |
| M7 / M8 / M9 | * | Mist / flood coolant on, coolant off. Queued with the motion. With `with-coolant` (off by default) they switch the coolant output: a single one, on while mist or flood is on (SKR Mini E3 V3 FAN2 PB15, SKR Pico FAN3 GPIO20, MKS Robin Nano V3.1 HE1 PB0, Nucleo-64 + CNC shield coolant enable A3/PB0, the simulator); off on `M410`/`M112`. Without it, the state only | DONE |
| M18 | `with-motion` | Disable steppers (alias of `M84`) | DONE |
| M20 | `with-sd-card` | List SD files: `<path> <size>`, those of the subdirectories with their path (4 levels; hidden ones excluded). `L`: also the long path (each entry by its long name, or its short one), Marlin's `M20 L`. `F"<dir>"` lists a directory | DONE |
| M21 | `with-sd-card` | Init SD card: initializes it again and opens its volume (it may have been changed; the BTT TFTs send it whenever their media menu is opened). Kept as it is while in use (print job) | DONE |
| M22 | `with-sd-card` | Release the SD card (nothing is written on it). Refused while it is in use (print job, file being written) | DONE |
| M23 | `with-sd-card + with-print-job` | Select SD file, named by short or long names (case-insensitive; also every path given to the SD commands). Answers `File opened: <name> Size: <bytes>` | DONE |
| M24 | `with-sd-card + with-print-job` | Start / resume SD print. Error without a selected file; `ok` (no effect) when already printing | DONE |
| M25 | `with-sd-card + with-print-job` | Pause SD print (effective once the planned moves are done). `ok` (no effect) when already paused | DONE |
| M27 | `with-sd-card + with-print-job` | SD print status: `SD printing byte <pos>/<size>` or `Not SD printing`. `S<secs>` auto-reports periodically (`S0` off) | DONE* |
| M28 / M29 | `with-sd-card` | Write the next lines of the channel to a file (`M28 <name>`) until `M29`. Not allowed while printing | DONE |
| M33 | `with-sd-card` | The long path of a file or directory (`/<long name>/...`, short names where there is no long one) | DONE |
| M37 | * | Dry run mode (`S1` on / `S0` off) | DONE |
| M73 | * | Print progress: `P` percentage, `R` remaining minutes. Without words, reports it (the file percentage when the slicer gave none). Stored with `with-print-job` | DONE |
| M79 | * | Software reset | DONE |
| M80 / M81 | `with-ps-on` | ATX power on / off. With `with-ps-on-default-on` (default on every board) the power is on at boot, without an `M80` | DONE |
| M82 / M83 | `with-motion` | Absolute / relative extruder mode | DONE |
| M84 | `with-motion` | Disable steppers | DONE |
| M92 | `with-motion` | Set steps per unit | DONE |
| M100 | * | Report memory usage | DONE |
| M104 / M109 | `with-hot-end` | Set / wait for hot-end temperature (`T<n>`: the hot-end of an extruder, the active one by default, with `NUM_EXTRUDERS` > 1) | DONE |
| M105 | * | Report temperatures (two decimals, built without heap): `T:` hot-end (the active one), `B:` bed, `C:` chamber (`with-chamber`); with more than one extruder, every hot-end as Marlin (`T0:`, `T1:`..., `@0:`, `@1:`...) | DONE |
| M106 / M107 | `with-fan-layer` or `with-fan-extra-1` | Fan on (`S` 0-255, full power by default; `P0` the layer fan, `P1` the extra fan with `with-fan-extra-1`) / layer fan off. Queued with the motion. `D1`: layer fan in dynamic mode (its `S` power is the minimum, kept over the travel, the retractions and while stopped; along the moves that extrude it rises linearly with the speed of the head, up to full power at `FAN_LAYER_FULL_POWER_SPEED_PS`, 200 mm/s by default; `S0`/`M107` still turn it off), `D0` back to constant power; it persists until changed, so the plain `M106 S` of the sliced files only change the minimum | DONE |
| M110 | * | Set current line number (host protocol) | DONE |
| M112 | * | Emergency stop (heaters off, motion aborted, alarm until `M999`) | DONE |
| M114 | `with-motion` | Report the position of the enabled axes (then `E`) and their step counts | DONE |
| M115 | * | Firmware name (`PrinThor`) and compiled version. With `marlin-compat`, in the Marlin protocol format, plus the `Cap:` list, derived from the enabled features | DONE |
| M117 | * | Display message, sent to the display channel: as a Marlin host notification (`//action:notification`) with `marlin-compat`, as `echo:` otherwise. Empty messages send nothing | DONE |
| M118 | * | Echo message to the host | DONE |
| M119 | `with-endstops` | Report endstop status (disabled axes report 0). With `marlin-compat`, each end-stop is named after its side: `x_min`/`y_min`, or `x_max`/`y_max` when built with `X_HOME_TO_MAX`/`Y_HOME_TO_MAX` | DONE |
| M122 | `with-motion + with-trinamic` | The micro-step counters (`MSCNT`) of the Trinamic drivers, once the queued moves end: `echo:M122 MSCNT X<n> Y<n>...` (`?`: a driver that does not answer; `busy`: the drivers held for more than 2 s, e.g. by a homing). Back at the same position, the same counters: no step was lost (an error of a multiple of 4 full steps cannot be seen). With `TMC_INIT_VERIFY=false` (a UART that cannot read) it answers that the drivers cannot be read | DONE |
| M140 / M190 | `with-hot-bed` | Set / wait for bed temperature | DONE |
| M141 / M191 | `with-chamber` | Set / wait for the chamber temperature (`S` waits only when heating, `R` heating and cooling, as `M190`) | DONE |
| M200 | `with-motion + with-volumetric-extrusion` | Volumetric extrusion (Marlin's `VOLUMETRIC_EXTRUSION`), on from the boot (Marlin's `VOLUMETRIC_DEFAULT_ON`) with a 1.75 mm filament (`DEFAULT_FILAMENT_DIAMETER_MM`): E words are volumes (mm³), as PrusaSlicer writes them with `use_volumetric_e` (without `M200`). `D<diameter>` sets the filament diameter and enables it (`D0` disables it), `S1`/`S0` enables/disables it, `L<mm³/s>` limits the volumetric flow of the extruding moves (0 to `VOLUMETRIC_EXTRUDER_LIMIT_MAX`, 20 by default as Marlin's; `0` unlimited, also when disabled): the planner slows down a move whose filament feed would exceed it. Its value at boot and after `M502` is `DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT` (Marlin's, 0 by default; Printhor Studio sets it from its maximum volumetric flow test and stores it in the EEPROM with its settings script). Without words, reports `M200 S<0/1> D<diameter> L<limit>`. In `M503`/`M500`, reset by `M502` (enabled, the default flow limit). `M115` reports `Cap:VOLUMETRIC:1` (supported, as Marlin). Without the feature, not implemented (as Marlin's `NO_VOLUMETRICS`) | DONE |
| M201 | `with-motion` | Max acceleration per axis | DONE |
| M203 | `with-motion` | Max feed rate per axis | DONE |
| M204 | `with-motion` | Starting acceleration (`P` print, `R` retract: the extruder-only moves, `G10`/`G11` included; `T` travel; `S` print and travel), as Marlin. Without `R`, the extruder-only moves take `P`. Of the head along its path, as `F` (the extruder excluded; on a Core-XY, not of the motors). In `M503`/`M500`, reset by `M502` | DONE |
| M205 | * | Corner speed change (Marlin's classic jerk): `X` (or `Y`), the largest velocity change at a junction, units/s (`0`: unlimited), one value for every axis. The other words (`Z`, `E`, `S`, `T`, `B`) are ignored: the S-curve jerk is set with `M800 J`. In `M503`/`M500`, reset by `M502`. Without `with-motion`, accepted without effect | DONE* |
| M206 | `with-motion` | Home offsets (applied on the next homing, as Marlin). Default: the board's `DEFAULT_HOME_OFFSET_FU` (0) | DONE |
| M207 / M208 | `with-firmware-retraction` | Firmware retraction (`S` length, `F` speed in mm/min, `Z` lift) / recover (`S` extra length, `F` speed) settings. Stored by `M500`, reported by `M503` | DONE |
| M218 | `with-e-axis + with-laser-or-spindle` | The offset of the laser or spindle tool (`T<NUM_EXTRUDERS>`, the default; any other `T` is an error): `X Y Z` of its tip from the probe (plus `M851`), or from the nozzle tip without a probe. Applied right away when the tool is selected. Without words, reports `echo:M218 T<n> X Y Z`. Default `DEFAULT_LASER_SPINDLE_OFFSET_FU` (0); in `M503`/`M500`, reset by `M502` | DONE |
| M211 | * | Soft end-stops: `S1`/`S0` enables/disables clipping the moves to the travel of the axes (on by default). Reports the state and the bounds in the Marlin format | DONE |
| M220 | * | Feed rate percentage (`S`, 10-999 %, as Marlin), applied to the moves planned from then on (G0/G1, arcs, splines). `B` backs up the current one, `R` restores it (Marlin order: `R`, then `B`, then `S`). Without words, reports `FR:<n>%`. Without `with-motion`, accepted without effect | DONE |
| M221 | * | Flow percentage of the extruder (`S`, 10-999 %, as Marlin), applied to the E displacement of the moves planned from then on. Only `T0` (single extruder). Without `S`, reports `echo:E0 Flow: <n>%`. Without `with-motion`, accepted without effect | DONE |
| M280 | `with-probe` | Servo position (`P0 S<angle>`, 0-180). Without `S`, reports the PWM state | DONE |
| M301 / M304 | `with-hot-end / with-hot-bed` | Hot-end / bed PID constants (`M301 E<n>`: the hot-end of an extruder, with `NUM_EXTRUDERS` > 1) | DONE |
| M309 | `with-chamber` | Chamber PID constants (`P`, `I`, `D`). Stored by `M500`, reported by `M503` | DONE |
| M302 | `with-hot-end + with-e-axis` | Cold extrusion prevention | DONE |
| M303 | `with-hot-end or with-hot-bed` | PID autotune by relay feedback (`E0` hot-end, `E1`... the other extruders, `E-1` bed, `E-2` chamber; `S` target, default 150/70/50; `C` min cycles, 3-20, default 5; `U1` applies the result). Runs in the temperature control loop: the host gets `ok` at its end and can poll temperatures meanwhile. Bias balancing, Fourier estimate of the ultimate gain, finishes once three cycles agree; classic Ziegler–Nichols (hot-end) / "no overshoot" (bed), as Marlin. Reported as Marlin (`bias/d/min/max`, `Ku/Tu`, `Kp/Ki/Kd` per cycle, temperatures every 2 s, `#define DEFAULT_Kp ...`) | DONE |
| M400 | `with-motion` | Wait for the queued moves to finish | DONE |
| T0, T1... | `with-e-axis` | Tool change: the extruder that extrudes from now on, after the queued moves (`NUM_EXTRUDERS` > 1; `T0` is accepted with one). An extruder the machine does not have: `echo:T<n> Invalid extruder`. With `with-laser-or-spindle`, the tool after the extruders (`T<NUM_EXTRUDERS>`, `T1` with one) is the laser or spindle: once the queued moves end, the G-code positions are those of its tip (`M218`); the machine does not move (as Marlin's `T<n> S1`) and the soft end-stops follow the tip. A nozzle selected again switches it off (`M5`) | DONE |
| M401 / M402 | `with-probe` | Deploy / stow the probe | DONE |
| M410 | `with-motion` | Quick stop: abort the current move and discard the queue | DONE |
| M420 | `with-mesh-leveling` | Bed leveling: `S1`/`S0` applies the mesh or not (`S1` needs one: `G29`, otherwise `echo:?Bed leveling needs a mesh`), `Z` the fade height (mm, `0`: no fade), `V` reports the mesh (Marlin's `Bilinear Leveling Grid:`). Reports `Bed Leveling ON/OFF` and the fade height. The motors do not move: the logical Z follows. Stored by `M500` (the mesh too), reset by `M502` | DONE |
| M500 / M501 | `with-eeprom` | Store / restore settings | DONE |
| M502 | * | Restore default settings | DONE |
| M503 | * | Report current settings, one whole line per setting (`S0`: settings only, as sent by the TFTs at boot) | DONE |
| M524 | `with-sd-card + with-print-job` | Abort SD print (interrupts the waits of the job, e.g. heating). `ok` (no effect) when nothing is printing | DONE |
| M572 | `with-motion` | Pressure advance as RepRapFirmware/Prusa (without `with-pressure-advance`) | Accepted, no effect |
| M572 | `with-motion + with-pressure-advance` | Pressure advance as RepRapFirmware and Prusa: `S<seconds>` is `M900 K`, `D0` only (Prusa's `W` smoothing ignored). Without `S`, reports `Advance K=<k>` | DONE |
| M593 | `with-motion + with-input-shaping` | Input shaping (Marlin's, plus the type): `F<Hz>` frequency (`0` disables it, else 20 Hz or above), `D<ratio>` damping (0-0.5), `T<type>` 0 ZV, 1 EI, 2 MZV, 3 ZVD, of the axes `X`/`Y` given (both without them). Defaults: ZVD, 40.01 Hz, 0.15 (tuned with `s_plot`; Marlin's: ZV, 40 Hz, 0.15). Without values, reports `M593 X F<f> D<d> T<t>` per axis. Applied from the next stop. In `M503`/`M500`, reset by `M502` | DONE |
| M800 | `with-motion` | S-curve jerk and motion execution metrics. `J<mm/s³>` sets the jerk of the motion axes, the axis words (`X Y Z E`...) the one of each axis; in `M503`/`M500`, reset by `M502`. Without words, reports the metrics (needs `motion-metrics`): the timing of the build (step clock, sampling, queues), ISR load, the step ticks in processor cycles (per kind of tick: idle, no step, 1 to 4+ motors stepping; their entry delay and the ticks lost), segments, planner and queue stats; `S0` resets them | DONE |
| M801 | `with-motion` | MCU operation cost benchmark (needs `mcu-bench`), after the timing of the build (step clock, sampling). Then, with the motors parked (it waits for the park), the step interrupt: its exact cost per tick (idle, 1 to 4 motors stepping) and the step rate of Klipper's benchmark (1 and 3 steppers), its windows stepping with the drivers disabled | DONE |
| M802 | `with-hot-end or with-hot-bed` | Thermistor readout of each heater (`T` hot-end, `B` bed, `C` chamber): the resistance measured, the temperature, the model that turns one into the other (`R25`, `beta`, `pullup`), and what the ADC measured (`adc` sample, its voltage `vadc` and the ADC reference in mV: `vref` measured with the MCU's internal reference, `vnom` nominal) | DONE |
| M851 | `with-motion` | Probe offset (`X Y Z`). Without words, reports `Probe Offset X Y Z` | DONE |
| M862.1 / M862.3 | `with-motion` | Prusa printer checks | Accepted, no effect |
| M900 | `with-motion` | Linear advance factor (without `with-pressure-advance`) | Accepted, no effect |
| M900 | `with-motion + with-pressure-advance` | Pressure advance (Marlin's linear advance): `K<seconds>` sets the factor (0-10, `0` disables it; 0.5 by default, `DEFAULT_PRESSURE_ADVANCE_K`), `T0` only (shared by every extruder: any `T` of the machine). Without `K`, reports `Advance K=<k>`. Applied to the extruding moves (E forward along with other axes) planned after it: the moves already queued keep theirs (no wait, no stop). In `M503`/`M500`, reset by `M502` | DONE |
| M907 | `with-motion` | Motor current (without `with-trinamic`) | Accepted, no effect |
| M907 | `with-motion + with-trinamic` | Run current of the Trinamic drivers (mA RMS, as Prusa's firmware; Marlin's `M906`): `X`/`Y`/`Z`/`E` (`E`: every extruder), positive values (saturated at the full scale of the driver). Written to the drivers right away (the current registers only: the motion goes on). Without words, reports `M907 E<mA> X<mA>...`. In `M503`/`M500`, reset by `M502` (the board defaults) | DONE |
| M999 | * | Clear the alarm state (homing required afterward) | DONE |

With `grbl-compat`, the GRBL status query (`?`) and `$` commands are also accepted.

Limitations:
* `M27 S` auto-reports are sent between job commands: while a command waits (full motion queue,
  heating) they are delayed. `M27 C` (current file name) is not implemented.
* `M220`/`M221` do not change the moves already queued, nor the firmware retraction (`G10`/`G11`),
  whose length and speeds are absolute (as Marlin).
* Without a step actuator (`with-motion-stepper` or `with-motion-broadcast`), moves are planned and
  tracked but executed virtually (as in dry run), so jobs keep progressing.

### 3D print GCode sample

    M73 P0 R87
    M73 Q0 S87
    M201 X1000 Y1000 Z200 E5000 ; sets maximum accelerations, mm/sec^2
    M203 X200 Y200 Z12 E120 ; sets maximum feedrates, mm / sec
    M204 P1250 R1250 T1500 ; sets acceleration (P, T) and retract acceleration (R), mm/sec^2
    M205 X8.00 Y8.00 Z0.40 E4.50 ; sets the jerk limits, mm/sec
    M205 S0 T0 ; sets the minimum extruding and travel feed rate, mm/sec
    M107
    ;TYPE:Custom
    M862.3 P "MK3" ; printer model check
    M862.1 P0.4 ; nozzle diameter check
    G90 ; use absolute coordinates
    M83 ; extruder relative mode
    M80 ; Power on
    G28 W ; home all without mesh bed level
    G80 ; mesh bed leveling
    G28 X Y; Park
    M104 S235 ; set extruder temp
    M140 S60 ; set bed temp
    M190 S60 ; wait for bed temp
    M109 S235 ; wait for extruder temp
    
    G1 Z0.2 F720
    G1 Y-3 F1000 ; go outside print area
    G92 E0
    G1 X60 E9 F1000 ; intro line
    G1 X100 E12.5 F1000 ; intro line
    
    G92 E0
    M221 S95
    
    ; Don't change E values below. Excessive value can damage the printer.
    M907 E430 ; set extruder motor current
    G21 ; set units to millimeters
    G90 ; use absolute coordinates
    M83 ; use relative distances for extrusion
    ; Filament-specific start gcode
    M900 K0.2
    M107
    ;LAYER_CHANGE
    ;Z:0.2
    ;HEIGHT:0.2
    ;BEFORE_LAYER_CHANGE
    G92 E0.0
    ;0.2
    
    
    G1 E-3.1 F3000
    G1 Z.4 F720
    ;AFTER_LAYER_CHANGE
    ;0.2
    G1 X76.782 Y74.538 F13200
    G1 Z.2 F720
    G1 E3.1 F3000
    M204 P800
    ;TYPE:Skirt/Brim
    ;WIDTH:0.42
    G1 F1200
    G1 X77.609 Y73.879 E.03317
    G1 X90.788 Y67.532 E.45862
    G1 X91.819 Y67.297 E.03317

### Laser GCode sample
    G21
    G90
    M206 X-45. Y-10. Z-20.; Laser offset
    G28; Homing
    G1 F3000. Z7.
    M107;svg#svg5 > g#layer89324 > path#rect2575
    G0 X12.6508 Y109.9950
    M4 S255
    G1 X112.6408 Y109.9950 F3000
    G1 X112.6408 Y10.0050 F3000
    G1 X12.6508 Y10.0050 F3000
    G1 X12.6508 Y109.9950 F3000
    M5
    G4

## Controlling the code size

The `release-opt` profile is the one of the published firmwares: optimized for size, with fat LTO,
without debug assertions nor overflow checks, and aborting on a panic. `release-speed` is the same
optimized for speed. The flash and RAM that each board, feature and parameter costs are measured
by Printhor Studio's `studio-footprint` (see [printhor-studio/README.md](printhor-studio/README.md)).

`cargo size` (cargo-binutils) and cargo-bloat give the totals and the largest functions. For a
breakdown by section and symbol:

```bash
brew install bloaty
bloaty target/thumbv7em-none-eabihf/release/printhor -d sections,symbols -n 0 --csv | bloaty-metafile > meta.json
```

Open meta.json with https://esbuild.github.io/analyze/ or any other tool

# Appendix

### Maintaining stack up to date

```bash
cargo install cargo-update
cargo-install-update install-update --all
```
