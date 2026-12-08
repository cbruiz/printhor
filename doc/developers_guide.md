# Developers guide

Printhor is a research and experimentation platform: the code favors clarity, numerical
robustness and resource efficiency. This guide covers the code organization, the build system,
the tests and the tools. The run-time design is in [system_architecture.md](system_architecture.md).

## Workspace

```text
printhor/                    the firmware (one binary for every board) and the s_plot tool
  src/bin/printhor.rs          boot and task spawning
  src/bin/motion/              motion profiles, chaining, interpolation, input shaping, pressure advance
  src/bin/hwa/                 controllers (motion, heaters, PWM, ADC, SD card, Trinamic...) and drivers
  src/bin/processing/          G-code parser, processor, multiplexed I/O, settings store
  src/bin/tasks/               async tasks (control, stepper, temperature, defer, print job...)
  src/bin/instrumentation/     data collection and plotting helpers (s_plot)
printhor-hwa-common/         the board contract (HwiContract), event bus, defer channel, kinematics, math
printhor-hwa-common-macros/  procedural macros (static controllers, vectors)
printhor-hwa-utils/          mutex strategies and controller wrappers
hwi-boards/                  one crate per board family (excluded from the workspace)
  printhor-hwi_native/         the native simulator
  printhor-hwi_skr_mini_e3/    BTT SKR Mini E3 V3.0 (STM32G0B1)
  printhor-hwi_mks_robin_nano/ MKS Robin Nano V3.1 (STM32F407)
  printhor-hwi_nucleo_64_arduino_cnc_hat/  Nucleo-64 F410RB / L476RG + Arduino CNC Shield
  printhor-hwi_rp_2040/        Raspberry Pi Pico and BTT SKR Pico V1.0 (RP2040)
  printhor-hwi_esp32/          ESP32-S3 (skeleton)
  printhor-hwi_boilerplate/    template for a new board
libs/                        submodules: async-gcode (fork), embassy
```

The board crates are path dependencies (`[patch.crates-io]` of the root `Cargo.toml`) and each one
is its own workspace, so they are built through `printhor` with a board feature.

## Features and profiles

Everything is selected with cargo features of `printhor/Cargo.toml`; most of them are forwarded to
the board crate (`printhor-hwi_xxx?/with-...`).

- **Board** (exactly one): `native` (default), `skr_mini_e3_v3`, `mks_robin_nano_v3_1`,
  `mks_robin_nano_v1_2`, `nucleo64-f410rb`, `nucleo64-l476rg`, `rp-2040`, `skr_pico_v1`: the board
  alone, its hardware and nothing else.
- **Board profiles**: `<board>_base`, the board with the options it usually runs
  (`skr_mini_e3_v3_base`, `mks_robin_nano_base`, `mks_robin_nano_v1_2_base`,
  `nucleo64-l476rg_base`, `nucleo64-f410rb_base`, `rp-2040_base`, `skr_pico_v1_base`), and
  `<board>_fdm`, the board as an FDM printer (`mks_robin_nano_fdm`, `mks_robin_nano_v1_2_fdm`,
  `skr_pico_v1_fdm`). The SKR Mini E3 V3 has no `_fdm` profile: its base plus `cartessian-fdm` and
  the options (see its README), or the published build `firmwares/P3Steel-skr_mini_e3_v3.conf`.
  An entry marked `# default` in a profile is on by default in Printhor Studio, which builds with
  the board and explicit features, never with a profile.
- **Machine profiles** (for the native simulator or as a base of the board profiles):
  `cartessian-fdm`, `cartessian-cnc` (the default), `core-xy-fdm`, `core-xy-cnc`,
  `anthropomorphic-quad-robot`.
- **Axes**: `with-x-axis` ... `with-e-axis`, and `with-a-axis` ... `with-w-axis`.
- **Kinematics**: Cartesian by default (`with-motion-cartessian-kinematics`),
  `with-motion-core-xy-kinematics`, `with-motion-anthropomorphic-kinematics`;
  `with-motion-delta-kinematics` is a stub (TODO).
- **Motion**: `with-motion`, `with-motion-chaining` (look-ahead), `with-arcs`, `with-beziers`,
  `with-pressure-advance`, `with-input-shaping`, `with-motion-core` (SKR Pico dual core, in its
  profiles), `with-mesh-leveling` (bilinear mesh, `G29`/`M420`: see
  [MESH_LEVELING.md](MESH_LEVELING.md)), `with-firmware-retraction` (`G10`/`G11`, `M207`/`M208`; on
  in the FDM profiles).
- **Peripherals**: `with-serial-usb`, `with-serial-port-1/2`, `with-endstops`, `with-homing`, `with-hot-end`, `with-hot-bed`,
  `with-chamber` (heated chamber, Incubation: native and MKS Robin Nano V3.1), `with-fan-layer`, `with-fan-extra-1`, `with-probe`, `with-laser-or-spindle`, `with-coolant`, `with-sd-card`, `with-print-job`,
  `with-trinamic`, `with-eeprom`, `with-ps-on` (with `with-ps-on-default-on`, a default of every board, the power
  supply is switched on at boot: `ATX_ON` without an `M80`; `M81`/`M80` as usual)...
- **Precision**: `float-point-f32-impl` (the MCU boards), `fixed-point-i64-impl` (Q31.32, the native
  board), `float-point-f64-impl`, `fixed-point-128-impl`, and `float-point-f32-qfplib-impl` (f32 on
  the routines of Qfplib-M0, a Cortex-M0/M0+ only, under the GPL v2: see
  [printhor-qfplib](../printhor-qfplib/README.md)). The highest one enabled wins (128-bit fixed point >
  f64 > i64 > f32 with Qfplib > f32). The motion code uses `hwa::math::Real`, never a primitive float,
  so it builds with any of them.
- **Protocol**: `marlin-compat` (Marlin replies and `M115` capabilities, needed by the BTT TFTs),
  `grbl-compat` (the GRBL `?` status and `$` commands).
- **Diagnostics**: `motion-metrics` (`M800`), `mcu-bench` (`M801`), `trace-commands`, `debug-*`,
  `verbose-timings`, `with-defmt` (logs through a debug probe).

Building for a board always takes `--no-default-features` (the default is the native simulator)
and the target of its MCU:

```shell
cargo build --bin printhor --profile release-opt --no-default-features \
  --features skr_mini_e3_v3_base,cartessian-fdm,with-motion-chaining,with-trinamic,with-eeprom \
  --target thumbv6m-none-eabi
```

`release-opt` is the profile of the published firmwares (`--release` keeps the debug assertions
and the overflow checks). A published build is described by a `firmwares/*.conf` file (features and
build-time parameters) and built with `tools/cicd_build_firmware.sh firmwares/<name>.conf`.

The machine parameters that are not features (frequencies, queue sizes, thermistors, directions,
homing...) are build-time environment variables read with `const_env`: see the `[env]` section of
`.cargo/config.toml` and each board README. Cargo does not rebuild when they change: touch the
board `mod.rs` or use another `--target-dir`.

The number of extruders is one of them, `NUM_EXTRUDERS` (1 by default; Incubation beyond), and an
exception: the `build.rs` of `printhor-hwa-common`, of the firmware and of the boards that drive
more than one set `cfg(multi_extruder)` when it is above 1 (and cargo rebuilds them when it
changes). The code of the extra extruders (their hot-ends, `T<n>`, the `T`/`E` words, the extra
EEPROM records) is under that cfg, so that a build with one extruder is the same as before.
The step pulses cost the same: `T<n>` swaps the step pin of the selected motor into the E slot of
the board's `StepActuator` (`StepActuatorTrait::select_extruder`), the direction and enable pins
drive every E motor. A board declares the extruders it drives with `HwiContract::MAX_EXTRUDERS` (1
by default), checks the variable in its `build.rs` for a clear message, and gives the extra
hot-ends in `HwiContext::extra_hot_end_pins` (`ExtraHotEnd*` types). The extra extruders share the
position, the flow, the pressure advance and the firmware retraction of the first; their hot-ends
take its thermistor model and PID defaults, with their own PID (`M301 E<n>`, stored by `M500`).
Native: `NUM_EXTRUDERS=2 cargo test --bin printhor --features integration-test integration` runs
the scenario `T47`.

## The native simulator

The native backend runs the whole firmware on the host with mocked peripherals (a simulated thermal
model for the heaters, an SD card image, an in-memory EEPROM). It reads G-code from the standard
input:

```shell
RUST_LOG=info cargo run --bin printhor                                          # CNC (default)
RUST_LOG=info cargo run --bin printhor --no-default-features --features native,cartessian-fdm  # FDM
```

To drive it with a host program (Pronterface, a script...), expose it as a pseudo-terminal:

```shell
cargo build --bin printhor
socat pty,link=printhor,rawer EXEC:target/debug/printhor,pty,rawer
```

The SD card image is `data/sdcard.img` (`PRINTHOR_SDCARD_IMG` selects another one).

## Tests

```shell
cargo test --workspace                                         # CNC machine on the simulator
cargo test --workspace --features cartessian-fdm               # FDM machine
cargo test -p printhor-hwa-common --features with-motion,with-all-axis   # HWA crate (f32)
RUST_LOG=info cargo run --features integration-test --bin printhor       # scripted scenarios
```

CI (`.github/workflows/rust.yml`) runs the full matrix with coverage (`cargo-llvm-cov` and `lcov`):
`printhor-hwa-common` with f32, f64 and fixed point; the native backend with the Cartesian, Core-XY
and anthropomorphic kinematics; the firmware as CNC, as FDM (with `motion-metrics`, pressure
advance, input shaping and simulated Trinamic drivers), as Core-XY and as the quadruped robot; and
the `s_plot`, `laser_plot` and `milling_plot` runs. It also builds the SKR Mini E3 V3 with every
FDM feature and fails when its code reaches the second flash bank (the flash prefetch would stay
off). Run the matrix before proposing a change to the motion or the processing.

Conventions of the tests:

- Unit tests live next to the code (`*_tests.rs` modules); the end-to-end scenarios run on the
  simulator (`tasks/task_integration.rs`).
- A known bug that is not fixed yet is documented by an `#[ignore]`d test named after it, which
  fails on the current code.
- Host micro-benchmarks are compiled with `perf-bench`.

## Tools

- **`s_plot`**: replays a G-code job through the real planner and step generator on the host and
  plots the position, speed, acceleration and step timing (gnuplot):

  ```shell
  cargo run --profile release --bin s_plot --features s-plot-bin
  ```

  `S_PLOT_GCODE` selects the job, `S_PLOT_SHAPER` / `S_PLOT_VIBRATION` force an input shaper and
  model the frame resonance, `S_PLOT_NO_SHOW` only writes the files (PDF and CSV).
- **`laser_plot`**: the same object (or any job) engraved with the laser. It runs the job through
  the same pipeline as `s_plot`, computes the power the laser emits exactly as the step executor
  sets it (once per step window), and measures the energy each millimeter of the path receives
  (power / speed, over the laser spot) against the programmed one (S / F). An engraving is uniform
  when every spot receives 100 %:

  ```shell
  cargo run --profile release --bin laser_plot --features laser-plot-bin
  ```

  Per laser mode (`M4` dynamic power, then `M3` constant power, for comparison) it writes:
  - `laser_plot_map-<mode>.pdf`, the object as engraved: the path colored by the energy per mm,
    green as programmed, blue lighter, orange to dark red darker (burnt), with the stops at which
    the laser stays on marked;
  - `laser_plot-<mode>.pdf`, along the time: the speed and the programmed one, the power emitted
    and the one that keeps the energy per mm constant (S·v/F), the energy per mm, and its
    distribution over the engraved length;
  - the CSV files of the samples and the spots, and a summary in the log (% of the engraved length
    within the tolerance, the darkest spot).

  A job without `M3`/`M4` is taken as a pen job (the default `pen-test.gcode`): pen down switches
  the laser on, pen up off. `LASER_PLOT_GCODE` selects the job, `LASER_PLOT_MODE` (`m4`, `m3`,
  `both`), `LASER_PLOT_POWER` (S of a pen job), `LASER_PLOT_SPOT_MM` (0.1), `LASER_PLOT_TOLERANCE`
  (10 %), `LASER_PLOT_ZOOM=<t0>,<t1>` (s), `LASER_PLOT_NO_SHOW`, and the motion limits as `s_plot`
  (`LASER_PLOT_SPEED_XY`...). Its unit tests: `cargo test --bin laser_plot --features laser-plot-bin
  -- tests::`. The module doc of `printhor/src/bin/laser_plot.rs` has the details.
- **`milling_plot`**: the same job milled, the counterpart of `laser_plot` for a spindle. It runs
  the job through the same pipeline, computes the spindle speed commanded once per step window and
  the speed reached (a first order system: `MILLING_PLOT_SPINDLE_TAU_S`), and measures the chip load
  (feed per tooth: length of path / tooth passes) against the programmed one, F / (S · teeth):

  ```shell
  cargo run --profile release --bin milling_plot --features milling-plot-bin
  ```

  `M4` is the adaptive speed: the spindle follows the speed of the path (S·v/F, the chip load of
  every tooth as programmed) from its lowest speed (`MILLING_PLOT_MIN_SPEED`, 30 %), at which it
  turns while stopped and over the rapids; `M3` keeps S all along (the slow parts rub). Per mode it
  writes `milling_plot_map-<mode>.pdf` (the path colored by the chip load: green as programmed,
  blue thinner, red an overload), `milling_plot-<mode>.pdf` (speed, spindle speed commanded /
  reached / uniform, chip load, distribution), the CSV files and a summary in the log. A job without
  `M3`/`M4` is a pen job: the spindle starts before the first plunge, pen down is in the material.
  The other settings (`MILLING_PLOT_GCODE`, `_MODE`, `_SPEED`, `_MAX_RPM`, `_TEETH`, `_CUT_Z`,
  `_WINDOW_MM`, `_TOLERANCE`, `_ZOOM`, `_NO_SHOW` and the motion limits) are described in the module
  doc of `printhor/src/bin/milling_plot.rs`. Its unit tests: `cargo test --bin milling_plot
  --features milling-plot-bin -- tests::`.
- **`M800`** (`motion-metrics`): step ticker load, stalls, planner and queue statistics measured on
  the target. `M800 S0` resets them. The step ticks are timed in processor cycles with the cycle
  clock of the ticker (SysTick, `HwiContract::ticker_elapsed_cycles`): per kind of tick (`idle`,
  `s0` a window without a step, `s1` to `s4` steps on 1 to 4+ motors) the average and longest cycles
  inside `do_tick`; the entry (cycles from the tick to `do_tick`: its minimum is the exception entry,
  the rest a delay by a critical section in thread mode or another interrupt); and the ticks lost
  (delayed past a whole period, from the time the ticker ran: one tick of resolution). Its load
  leaves out the exception return and its own bookkeeping, which costs ~185 cycles per tick on the
  M0+ (`M801` with and without the feature): production profiles leave it off. `M800` also sets the S-curve jerk (units/s³, always built): `J` on every motion axis, the
  axis words (`M800 E200000 X40000 Y40000 Z2000`) on each one, after `J`. `M503` reports it as an
  `M800` line. It is not Marlin's jerk: that one (`M205 X Y`, units/s) is the corner speed change.
- **`M801`** (`mcu-bench`): cost of the arithmetic and of the motion hot paths on the target. Then
  the step interrupt, once the motors are parked (it waits up to 15 s, with the move queue locked):
  its exact cost per tick, idle and with 1 to 4 motors stepping on every tick (from the slowdown of
  an integer loop: exception entry and exit included), and Klipper's step rate benchmark (the
  shortest ticker period at which 1 and 3 steppers step on every tick without losing ticks;
  `steppers × clock / interval`). Its windows step with the drivers disabled, a whole number of
  electrical cycles per motor. Not on the native simulator nor with `with-motion-core`.
- **`M100`**: heap and stack usage.
- The `*_perf.md` files of the boards (`SKR_perf.md`, `MKS_perf.md`, `SKR_PICO_perf.md`) are examples
  of benchmarks done with these tools.

## Adding a board

1. Copy `hwi-boards/printhor-hwi_boilerplate` to `hwi-boards/printhor-hwi_<name>` and replace every
   `todo!()`:
   - `board/mod.rs`: `impl HwiContract for Contract`: the constants (frequencies, queue sizes, axes,
     steps per mm, limits, thermistors...), the types and `init()`, which brings up the peripherals
     and returns an `HwiContext`; plus the ticker hooks (`setup_ticker`, `pause_ticker`,
     `resume_ticker`) and `sys_reset` / `sys_stop`.
   - `board/types.rs`: the mutex strategy of every shared controller (no-op locks for a single
     executor, critical-section locks for what an interrupt or another core also touches).
   - `board/device.rs` and `board/io.rs`: the peripheral types and their adapters.
   - A `memory.x`, exported to the firmware build script through `links` metadata (see the
     `build.rs` of an existing board).
2. Wire it into the firmware:
   - `printhor/Cargo.toml`: the optional dependency, a board feature and its profile, and the
     forwarding of each `with-*` feature (`printhor-hwi_<name>?/with-...`).
   - `printhor/src/bin/hwa/hwi/mod.rs`: re-export the crate under the board feature.
   - `printhor/build.rs`: link its `memory.x`.
   - The root `Cargo.toml`: `[patch.crates-io]` and `exclude`.
   - `.cargo/config.toml`: a runner for `--cfg board="<name>"` (probe-rs, or a flashing script).
3. Start with the motion (step/dir pins, the step ticker, the end-stops), then the serial channels,
   then the rest. Document it in a board README.

## Conventions

- `no_std` for the embedded targets: no std dependencies, no heap formatting in the hot or the
  emergency paths, no `unwrap`/`panic!` in the firmware core.
- Embassy async patterns rather than busy waits; every wait on external hardware is bounded.
- Code, comments, logs and documentation in English.
- Feature maturity: `TODO` → `Draft` → `Incubation` → `Testing` → `Functional` → `Done`.
- Precision matters: respect the configurable numeric types and check the results with the f64
  and fixed-point builds.

## Simulation

The simulator is a regular board (`printhor-hwi_native`): the firmware does not know it runs on a
host. Its peripherals are mocks (`board/mocked_peripherals`): pins that record their state, a PWM,
a 12-bit ADC that reads the thermistors of a simulated heater model, an SD card on an image file,
an in-memory EEPROM (persisted to the file in `PRINTHOR_EEPROM_FILE`, when set), a simulated
Trinamic UART, and a step ticker driven by a high-priority host thread. It is what the
tests and `s_plot` run on, so a scenario reproduced there can be debugged with the usual host tools.
