![Minimum Rust: 1.99](https://img.shields.io/badge/Minimum%20Rust%20Version-1.99-green.svg)
[![crates.io](https://img.shields.io/crates/v/prinThor.svg)](https://crates.io/crates/prinThor)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
![Discord Shield](https://discordapp.com/api/guilds/1169965662618259456/widget.png?style=shield)

<h3>Printhor: The highly reliable but not necessarily functional 3D printer and robotics firmware</h3>

<h5><p align="center"><i>If you are using this product or like the project, please <a href="https://github.com/cbruiz/printhor/stargazers">★</a> this repository to show your support! 🤩</i></p></h5>

# Overview

One HWI (hardware interface) crate per supported board, each implementing the contract of
[printhor-hwa-common](../printhor-hwa-common/README.md):

| Crate                                                                                | Board                                   | Status            |
|--------------------------------------------------------------------------------------|-----------------------------------------|-------------------|
| [printhor-hwi_native](printhor-hwi_native/README.md)                                 | Native simulator                        | Functional        |
| [printhor-hwi_skr_mini_e3](printhor-hwi_skr_mini_e3/README.md)                       | SKR Mini E3 V3.0                        | Functional        |
| [printhor-hwi_mks_robin_nano](printhor-hwi_mks_robin_nano/README.md)                 | MKS Robin Nano v3.1                     | Testing           |
| [printhor-hwi_mks_robin_nano](printhor-hwi_mks_robin_nano/README.md#mks-robin-nano-v12) | MKS Robin Nano v1.2                   | Incubation        |
| [printhor-hwi_nucleo_64_arduino_cnc_hat](printhor-hwi_nucleo_64_arduino_cnc_hat/README.md) | Nucleo-f410rb/l476rg + Arduino CNC Hat v3 | Functional        |
| [printhor-hwi_rp_2040](printhor-hwi_rp_2040/README.md)                               | Raspberry Pi RP2040                     | Draft             |
| [printhor-hwi_esp32](printhor-hwi_esp32/README.md)                                   | ESP32-S3-WROOM                          | Naïve Skeleton    |

`printhor-hwi_boilerplate` is a starting point for new boards.

# Build-time overrides

The defaults of a board (the constants of its `HwiContract` implementation) can be changed at build
time with environment variables, without editing its sources. The name of a variable is the name of
the constant:

- **Scalars** (`#[const_env::env_item("NAME")]`): the variable `NAME`. E.g.
  `STEP_PLANNER_CLOCK_FREQUENCY`, `MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY`, `SEGMENT_QUEUE_SIZE`,
  `U_SEGMENT_QUEUE_SIZE`, `HOT_END_THERM_BETA`, `SERIAL_PORT1_BAUD_RATE`, `TRINAMIC_RSENSE_OHMS`,
  `TRINAMIC_HOLD_MULTIPLIER`, `SD_CARD_MAX_FILES`...
- **Per-axis vectors** (`hwa::make_vector_real!(env = "NAME", ...)` and `hwa::make_vector!(env = "NAME", ...)`):
  one variable per axis, `NAME_<AXIS>` with the axis in upper case (`E`, `X`, `Y`, `Z`, `A`, `B`,
  `C`, `I`, `J`, `K`, `U`, `V`, `W`). An axis missing from the source gets the value of its variable
  (if the axis is enabled). The vectors are:

  | Constant                        | Unit                       | Boards                             |
  |---------------------------------|----------------------------|------------------------------------|
  | `DEFAULT_WORLD_SIZE_FU`         | world units (mm): the travel, the printable area | all             |
  | `DEFAULT_WORLD_ORIGIN_WU` | world units (mm): the offset to origin, from the world origin to the homing point | all (0 by default; SKR Mini E3 cartesian, anthropomorphic) |
  | `DEFAULT_WORLD_CENTER_FU`       | frame units (mm): the world center, by convention home offset + size / 2 | all |
  | `DEFAULT_HOME_OFFSET_FU`        | frame units (mm): the default `M206`, where the world origin is in the frame | all (0 by default)          |
  | `DEFAULT_PROBE_OFFSET_FU`       | frame units (mm): the default `M851` | all (0 by default; SKR Mini E3 cartesian) |
  | `DEFAULT_Z_PROBE_POINT_FU`      | frame units (mm): where the probe homes Z | all with a probe (center of the travel by default) |
  | `HOMING_FEED_RATE_PS`           | units/s                    | all (none by default; SKR Mini E3 cartesian, SKR Pico) |
  | `DEFAULT_MAX_SPEED_PS`          | units/s                    | all                                |
  | `DEFAULT_MAX_ACCEL_PS`          | units/s²                   | all                                |
  | `DEFAULT_MAX_JERK_PS`           | units/s³                   | all                                |
  | `DEFAULT_UNITS_PER_WU`          | full steps per world unit  | all                                |
  | `DEFAULT_MICRO_STEPS_PER_AXIS`  | micro-steps (integer)      | all                                |
  | `TRINAMIC_RUN_CURRENT_MA`       | mA RMS (integer)           | SKR Mini E3, SKR Pico              |
  | `SERVO_DIRECTION`               | ±1                         | anthropomorphic (native, Nucleo L476) |

  The postfix of the geometry constants is their units: `_WU` (World Units) a magnitude of the
  machine, not tied to any point; `_FU` (Frame Units) a coordinate relative to the frame origin
  `X0 Y0 Z0` or its center. Both in the world unit magnitude (mm). See
  [the coordinate system](../doc/COORDINATE_SYSTEM.md).

- **Reals** (`hwa::make_real!(env = "NAME", ...)`): the variable `NAME`. E.g.
  `DEFAULT_TRAVEL_SPEED_PS` and `DEFAULT_CORNER_SPEED_CHANGE_PS` (all boards: 5 by default, 7 on the SKR Mini E3).

The values are plain decimal numbers (`600`, `-17.3`, `0.11`; `_` separators allowed, no exponent):
an integer is accepted for a real. The integer vectors (micro-steps, currents) take integers. An
invalid value fails the build with an error naming the variable.

They are set in the `[env]` table of the `.cargo/config.toml` of the directory cargo runs from (e.g.
[printhor/.cargo/config.toml](../printhor/.cargo/config.toml)), or in the environment of cargo:

```shell
DEFAULT_MAX_SPEED_PS_X=500 DEFAULT_UNITS_PER_WU_E=93 STEP_PLANNER_CLOCK_FREQUENCY=40000 \
  cargo build --release --no-default-features --features skr_mini_e3_v3_base --target thumbv6m-none-eabi --bin printhor
```

```toml
[env]
DEFAULT_MAX_SPEED_PS_X = "500"
# The environment of cargo wins over [env] unless forced:
DEFAULT_UNITS_PER_WU_E = { value = "93", force = true }
```

Cargo rebuilds the board crate when one of these variables changes (they are recorded as
environment dependencies of the crate), and only then.

These are the defaults at power-up. The runtime settings (`M92`, `M201`, `M203`, `M204`, `M205`,
`M206`, `M851`, `M907`...) override them, and on the boards with an EEPROM the settings saved with
`M500` are loaded over them at boot.
