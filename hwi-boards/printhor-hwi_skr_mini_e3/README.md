![Minimum Rust: 1.99](https://img.shields.io/badge/Minimum%20Rust%20Version-1.99-green.svg)
[![crates.io](https://img.shields.io/crates/v/printhor-hwi_skr_mini_e3.svg)](https://crates.io/crates/printhor-hwi_skr_mini_e3)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
![Discord Shield](https://discordapp.com/api/guilds/1169965662618259456/widget.png?style=shield)

<h3>Printhor: The highly reliable but not necessarily functional 3D printer and robotics firmware</h3>

<h5><p align="center"><i>If you are using this product or like the project, please <a href="https://github.com/cbruiz/printhor/stargazers">★</a> this repository to show your support! 🤩</i></p></h5>

# Overview

The [BIGTREETECH SKR Mini E3 V3.0](https://github.com/bigtreetech/BIGTREETECH-SKR-mini-E3) (See
[datasheets/SKR_MINI_E3-V3.0](../../datasheets/SKR_MINI_E3-V3.0)): STM32G0B1RET6 (Cortex-M0+ at
64 MHz, no FPU, 512 KB of flash, 8 KB of them for the bootloader, and 144 KB of RAM, 128 KB of
them used) and four TMC2209 drivers on a shared UART. Status: **Functional**.

The firmware is linked behind the BTT bootloader (at `0x08002000`): `firmware.bin` is copied to the
SD card, and the bootloader flashes it at the next power on.

### Binary image production

The `skr_mini_e3_v3_base` profile is the board alone with its serial ports (the USB port, the
host, and the TFT header, the display, at 250000 baud: `SERIAL_PORT2_BAUD_RATE`): the machine is
added with its features. For instance, an
FDM printer (`cartessian-fdm`: the hot-end, the hot-bed and the layer fan) with the look-ahead
chaining, the TMC2209 drivers and the settings in the EEPROM:

```shell
cargo objcopy --profile release-opt --no-default-features \
  --features skr_mini_e3_v3_base,cartessian-fdm,with-motion-chaining,with-trinamic,with-eeprom \
  --target thumbv6m-none-eabi --bin printhor -- -O binary firmware.bin
```

`release-opt` is the profile of the published firmwares (optimized for size, without debug
assertions nor overflow checks). Sizes as of 0.1.0 (`firmware.bin`):

| Build                                                     | `release-opt` | `--release` |
|-----------------------------------------------------------|---------------|-------------|
| `skr_mini_e3_v3_base` (the board alone, no motion)        | 57.5 KB       | 62.5 KB     |
| The FDM printer above                                     | 174.7 KB      | 184.5 KB    |
| [P3Steel](../../firmwares/P3Steel-skr_mini_e3_v3.conf) (published) | 243.9 KB      | -           |

The P3Steel build is the complete configuration of a real machine (BLTouch probe, SD card print
jobs, Marlin protocol for a BTT TFT35, pressure advance, input shaping, PS-ON...), with its
build-time parameters. It is built (into `dist/`) with:

```shell
tools/cicd_build_firmware.sh firmwares/P3Steel-skr_mini_e3_v3.conf
```

[Printhor Studio](../../printhor-studio/README.md) builds any other configuration, with the flash
and RAM cost of each option.

### FDM printer

Wiring (from the board schematic). Add `with-fan-extra-1` to also drive FAN1:

| Function             | Pin | Peripheral         |
|----------------------|-----|--------------------|
| Hot-end thermistor   | PA0 | ADC1 (TH0)         |
| Hot-bed thermistor   | PC4 | ADC1 (THB)         |
| Hot-end heater (HE0) | PC8 | TIM3_CH3 (100 Hz)  |
| Hot-bed heater (BED) | PC9 | TIM3_CH4 (100 Hz)  |
| Layer fan (FAN0)     | PC6 | TIM3_CH1 (100 Hz)  |
| Extra fan (FAN1)     | PC7 | TIM3_CH2 (100 Hz)  |
| Coolant (FAN2, `with-coolant`) | PB15 | TIM15_CH2 (100 Hz), on/off: `M7`/`M8` on, `M9` off |
| Laser TTL (Neopixel1 header, `with-laser-or-spindle`) | PA8 | LPTIM2_OUT (AF5, 5 kHz): `M3`/`M4`/`M5`; off: a GPIO output, low |

Thermistors: 100K NTC B3950 with a 4.7K pull-up (`HOT_END_THERM_*`/`HOT_BED_THERM_*`, overridable
in `.cargo/config.toml`). Tune the PID constants with `M303` before printing.

Thermistors: 100K NTC B3950 with a 4.7K pull-up (`HOT_END_THERM_*`/`HOT_BED_THERM_*`, overridable
in `.cargo/config.toml`). Tune the PID constants with `M303` before printing.

The motion defaults (`board_stm32g0/mod.rs`, cartesian), overridable at build time:

| Setting                     | Default                                                     | Marlin's equivalent                        |
|-----------------------------|-------------------------------------------------------------|------------------------------------------|
| Steps per mm                | X/Y 80, Z 400 (8 micro-steps), E 100 (2 micro-steps): 10, 50 and 50 full steps/mm | `DEFAULT_AXIS_STEPS_PER_UNIT`  |
| Max feed rate               | X/Y 500, Z 100, E 300 mm/s                                  | `DEFAULT_MAX_FEEDRATE`         |
| Max acceleration            | X/Y 3000, Z 500, E 3000 mm/s²                               | `DEFAULT_MAX_ACCELERATION`     |
| S-curve jerk (`M800`)       | X/Y 40000, Z 20000, E 200000 mm/s³                          | (none: Marlin has no S-curve jerk) |
| Corner speed change (`M205 X`) | 7 mm/s                                                   | `CLASSIC_JERK` `DEFAULT_XJERK` |
| Driver run current          | X/Y/Z 580 mA, E 800 mA RMS, hold ×0.5 (R_sense 0.11 Ω)      | `*_CURRENT`, `HOLD_MULTIPLIER` |
| Probe offset (`M851`)       | X 33, Y -4, Z -4.8                                          | `NOZZLE_TO_PROBE_OFFSET`       |
| Position after homing       | X -17.3, Y -21, Z 0 (bed plane); travel X -17.3..202.7, Y -21..199, Z 0..220 | `*_MIN_POS`, `*_MAX_POS` |
| Homing feed rate            | 51, 51, 5 mm/s (X/Y back-off and slow approach 12.75, Z slow approach 1.25 mm/s) | `HOMING_FEEDRATE_MM_M`, `HOMING_BUMP_DIVISOR` |
| Micro-step interpolation    | All the drivers, the extruder included (none with `TMC_INTERPOLATE_ALL_AXES=false` at build time) | `*_INTERPOLATE`         |
| Step ticker / sampling      | 40 kHz (500 mm/s at 80 steps/mm) / 125 Hz, 16 windows of step queue (Core-XY: 50 kHz) | `STEP_TIMER` rate       |

Steps per mm are full steps per mm times the micro-steps (`M92` changes them). The settings stored
in the EEPROM (`M500`) are restored at boot instead: `M502` and `M500` apply these defaults.

The step ticker and sampling frequencies were chosen by measuring the board: see
[SKR_perf.md](SKR_perf.md). On this 64 MHz Cortex-M0+ the CPU is the limit: `motion-metrics` is
off by default (add it to the features to diagnose with `M800`). The hot paths of the motion can run
from RAM (`motion-in-ram`, off by default: add it to the features, see
[Code in RAM](SKR_perf.md#code-in-ram-motion-in-ram)).

### TMC2209 drivers (`with-trinamic`)

Validated on the board. The four drivers share USART4 (TX PC10, RX PC11, with DMA) at
4096 baud (`TRINAMIC_UART_BAUD_RATE`), addresses X 0, Y 2, Z 1, E 3. They are configured whenever
they are powered (micro-steps, interpolation, run and hold current), the configuration read back to
verify it (`TMC_INIT_VERIFY`), and checked periodically while the machine is idle: the motion waits
for healthy drivers. `M907` sets the run current (mA RMS) right away; `M503`/`M500` keep it.

### Step engine (`step-engine-dma`, experimental)

Not run on the board yet. With `step-engine-dma`, each motor plays its steps from a ring of absolute
times (its **step stream**), instead of the step ticker's interrupt on every tick (see
`src/board_stm32g0/step_engine.rs` and `srk_timer_engine_opt.md`). The DMA of the STM32G0 cannot
write the GPIO ports, so the STEP pins become outputs of two timers that run free, in lockstep
(TIM1 starts TIM2), a count every 2⁻⁶ of a tick (390.625 ns). Each channel toggles its pin at its
compare, and that match loads the next time of its ring:

| Motor | STEP pin | Timer output | Its stream |
|-------|----------|--------------|------------|
| X | PB13 | TIM1_CH1N (AF2) | DMA2 CH1 (request 20, 16 bits) |
| Y | PB10 | TIM2_CH3 (AF2) | DMA2 CH2 (request 28, 32 bits) |
| E | PB3 | TIM2_CH2 (AF2) | DMA2 CH3 (request 27, 32 bits) |
| Z | PB0 | TIM1_CH2N (AF2) | its compare interrupt (TIM1_CC, level 0): no fourth DMA channel |

- The engine's interrupt is TIM2's compare 4 (level 1). It runs each motor's DDA over a whole
  window of the motion (tens of cycles per step, nothing per tick), refills the rings ahead and
  writes the DIR pins, the enables and the tools at their time. A motor without steps is parked:
  its output forced to its level, its stream off.
- The homing and the probing still run on the step ticker (the STEP pins go back to GPIO outputs).
- The BLTouch servo (PA1) moves from TIM2_CH2 to TIM15_CH1N (AF5).
- Not available with it: serial port 1 (its DMA2 CH2/CH3), and the probe together with the
  coolant (both on TIM15). The laser on PA8 is: it runs on LPTIM2, not on PA8's TIM1_CH1.
- Build parameters: `STEP_PULSE_MODE` (`edge` with `with-trinamic`, else `pulsed`),
  `STEP_PULSE_WIDTH_NS` (2000), `STEP_ENGINE_RING_ENTRIES` (64 per motor: 768 bytes),
  `MAX_STEP_RATE` (28000 edge, 24000 pulsed: the cap measured before the streams, kept until they
  are measured).
- `M800` prints its counters (windows stretched, underruns, parks, motor-ticks and the busy time of
  its interrupt).

### Settings persistence (EEPROM)

With the `with-eeprom` feature, the on-board AT24C32 (4KB) EEPROM stores the settings:

| Function   | Pin | Peripheral                         |
|------------|-----|------------------------------------|
| EEPROM SCL | PB6 | I2C1 (400 kHz, DMA1 CH4/CH5)       |
| EEPROM SDA | PB7 | I2C1                               |

`M500` stores the steps per unit (`M92`), max feed rates (`M203`), max accelerations (`M201`), the
starting accelerations (`M204`), the corner speed change (`M205`), the S-curve jerk (`M800`), home
offsets (`M206`), firmware retraction (`M207`/`M208`), the PID constants (`M301`/`M304`), the cold
extrusion settings (`M302`) and, when built in, the probe offset (`M851`), the motor currents
(`M907`), pressure advance (`M900`), input shaping (`M593`) and volumetric extrusion (`M200`). They
are restored at boot and with `M501`. `M502` restores the defaults (in memory: `M500` stores them).

### Run with a J-Link/SWD probe

The runner (`probe-rs`, selected by the `board` cfg) flashes behind the bootloader, at
`0x08002000`. The logs (defmt over RTT) need the `with-defmt` feature; `DEFMT_LOG` sets their level:

```shell
DEFMT_LOG=info RUST_BACKTRACE=1 RUSTFLAGS='--cfg board="skr_mini_e3_v3"' cargo run --release --no-default-features \
  --features skr_mini_e3_v3_base,cartessian-fdm,with-motion-chaining,with-trinamic,with-eeprom,with-defmt \
  --target thumbv6m-none-eabi --bin printhor
```
