![Minimum Rust: 1.99](https://img.shields.io/badge/Minimum%20Rust%20Version-1.99-green.svg)
[![crates.io](https://img.shields.io/crates/v/prinThor.svg)](https://crates.io/crates/prinThor)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)

<h3>Printhor: The highly reliable but not necessarily functional 3D printer and robotics firmware</h3>

<h5><p align="center"><i>If you are using this product or like the project, please <a href="https://github.com/cbruiz/printhor/stargazers">★</a> this repository to show your support! 🤩</i></p></h5>

# Documentation

Printhor is a research and experimentation firmware for FDM printers, CNC machines, laser
engravers and robots, written in Rust on top of Embassy. These documents explain how to run it on a
machine, how it works inside, and the mathematics behind its motion. The list of supported G-codes
and the status of each feature are in the [root README](../README.md).

## Using printhor

* [User guide](user_guide.md): building and flashing a board, the build-time and the stored
  settings, calibration (steps, thermistors, PID, probe, input shaping, pressure advance, laser,
  CNC planes and coolant) and troubleshooting.
* The board guides: wiring, pinout, profiles and flashing of each board.

  | Board | Guide | Performance |
  |---|---|---|
  | BTT SKR Mini E3 V3.0 | [README](../hwi-boards/printhor-hwi_skr_mini_e3/README.md) | [SKR_perf.md](../hwi-boards/printhor-hwi_skr_mini_e3/SKR_perf.md) |
  | MKS Robin Nano V3.1 | [README](../hwi-boards/printhor-hwi_mks_robin_nano/README.md) | [MKS_perf.md](../hwi-boards/printhor-hwi_mks_robin_nano/MKS_perf.md) |
  | BTT SKR Pico V1.0 and Raspberry Pi Pico (RP2040) | [README](../hwi-boards/printhor-hwi_rp_2040/README.md) | [SKR_PICO_perf.md](../hwi-boards/printhor-hwi_rp_2040/SKR_PICO_perf.md) |
  | Nucleo-64 F410RB / L476RG + Arduino CNC Shield | [README](../hwi-boards/printhor-hwi_nucleo_64_arduino_cnc_hat/README.md) | |
  | ESP32-S3 (skeleton) | [README](../hwi-boards/printhor-hwi_esp32/README.md) | |
  | Native simulator | [README](../hwi-boards/printhor-hwi_native/README.md) | |

* [Thermal sensors](thermal_sensors.md): the thermistor circuit, its parameters and the heater
  protections.

## How it works

* [System architecture](system_architecture.md): the crates, the boot, the async tasks, the shared
  controllers, the event bus, the deferred answers, the state machines and the motion pipeline,
  from a G-code line to the step pulses (with the diagram of its components).
* [Developers guide](developers_guide.md): the workspace, the cargo features and profiles, the
  native simulator, the tests, the plotting tools (`s_plot`, `laser_plot`, `milling_plot`) and how
  to add a board.

## The motion and the heaters

* [Coordinate system](COORDINATE_SYSTEM.md): the axes (Y on a moving bed printer, and how to tell
  an inverted motor from an end-stop on the other side), the logical, native and motor frames, how
  the homing ties the G-code coordinates to the end-stops (offset to origin, world size, `M206`,
  `M851`), the units convention of the parameters (`_WU` World Units, `_FU` Frame Units), the
  world center and the soft end-stops, with a worked example.
* [Hybrid motion profile](MOTION_PROFILE.md): the jerk-limited double S-curve and the polynomial
  blend every move is executed along, and how the look-ahead chains them.
* [Input shaping](INPUT_SHAPING.md): `M593`, feature `with-input-shaping`.
* [Pressure advance](PRESSURE_ADVANCE.md): `M900` (and `M572`), feature `with-pressure-advance`.
* [Mesh bed leveling](MESH_LEVELING.md): `G29`, `M420`, feature `with-mesh-leveling`.
* [PID autotune](PID_AUTOTUNE.md): `M303`, the relay experiment and the Ziegler–Nichols rules.

### The motion in a nutshell

A move goes through three stages, each one at its own rate (see
[The motion pipeline](system_architecture.md#the-motion-pipeline)):

1. **Planning**, when the command arrives. The move is decomposed as a **unit direction vector**
   and a **distance**: the motion profile only deals with the distance along the path, and each
   axis advances by the unit vector times the distance travelled. The planner applies the
   kinematics and the limits of every axis (speed, acceleration, jerk) and queues the move; with the
   look-ahead (`with-motion-chaining`) the queued moves are re-planned so that they keep their
   speed and acceleration through the corners.
2. **Sampling**, in the stepper task. The profile of the head move (the hybrid S-curve) is
   evaluated at a fixed sampling frequency, and each interval between two samples becomes a **step
   window**: how many steps every motor gives in it, with a step rate that varies linearly from the
   speed at its start to the speed at its end (a second-order DDA). The pressure advance and the
   input shaping act here.
3. **Stepping**, in a timer interrupt. A tick at a higher, fixed frequency emits the step pulses
   that are due, and applies the tool actions (fans, laser or spindle, coolant) exactly where the
   motion reaches them.

The queues between the stages absorb the delays of the tasks: a late sample does not change the
pulses, as long as the queue of windows does not run empty.
