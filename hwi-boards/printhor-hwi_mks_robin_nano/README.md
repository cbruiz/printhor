![Minimum Rust: 1.99](https://img.shields.io/badge/Minimum%20Rust%20Version-1.99-green.svg)
[![crates.io](https://img.shields.io/crates/v/printhor-hwi_mks_robin_nano.svg)](https://crates.io/crates/printhor-hwi_mks_robin_nano)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
![Discord Shield](https://discordapp.com/api/guilds/1169965662618259456/widget.png?style=shield)

<h3>Printhor: The highly reliable but not necessarily functional 3D printer and robotics firmware</h3>

<h5><p align="center"><i>If you are using this product or like the project, please <a href="https://github.com/cbruiz/printhor/stargazers">★</a> this repository to show your support! 🤩</i></p></h5>

# Overview

This crate supports two boards, selected with a feature: the [MKS Robin Nano V3.1](https://www.makerbase.store/pages/mks-robin-nano-v3-1-intro)
(`mks_robin_nano_v3_1`, STM32F407VET6) and the MKS Robin Nano V1.2 (`mks_robin_nano_v1_2`, STM32F103VET6, see
[below](#mks-robin-nano-v12)). Both are still a work in progress.

### Flash layout (MKS bootloader)

The firmware is linked behind the MKS bootloader, at `0x0800C000` (as Marlin), so it can be updated from
the SD card (the bootloader flashes `Robin_nano35.bin` or `Robin_nano43.bin`, by the display of the board: 3.5" or
4.3", and renames it to `.CUR`) or
with an ST-Link/SWD probe without erasing the bootloader (the application starts on flash sector 3).
`VTOR` is set by cortex-m-rt (`set-vtor`) to the vector table as linked.

The `without-bootloader` feature of printhor links it at `0x08000000` instead (it overwrites the bootloader).

If the bootloader was overwritten, restore it (`nano_v3_bootloader.bin`, in this directory) with the probe:

```shell
probe-rs download --chip STM32F407VETx --chip-erase --binary-format bin --base-address 0x08000000 --verify nano_v3_bootloader.bin
```

The board boots without an SD card: the card is mounted later on demand (`M21`).

### Binary image production

The `firmware.bin` file, ready to be copied to the SD card, can be produced with the following command line:

```shell
cargo objcopy --profile release-opt --no-default-features --features mks_robin_nano_base --target thumbv7em-none-eabihf --bin printhor -- -O binary firmware.bin
```

`release-opt` is the profile of the published firmwares (optimized for size, without debug assertions nor overflow
checks); `--release` keeps them. Sizes as of 0.1.0 (`firmware.bin`, of the 464 KB of flash behind the bootloader; RAM:
static data, of 128 KB):

| Build                                            | `release-opt` | `--release` | RAM     |
|--------------------------------------------------|---------------|-------------|---------|
| `mks_robin_nano_base` (X/Y motion, no heaters)   | 170.0 KB      | 182.5 KB    | 23.8 KB |
| `mks_robin_nano_fdm` (FDM printer, below)        | 213.5 KB      | 226.5 KB    | 29.8 KB |
| `mks_robin_nano_base` + `with-defmt` (logs)      | -             | 242.9 KB    | 24.9 KB |

### FDM printer

The `mks_robin_nano_fdm` profile enables the hot-end, the hot-bed and the fans:

```shell
cargo objcopy --profile release-opt --no-default-features --features mks_robin_nano_fdm --target thumbv7em-none-eabihf --bin printhor -- -O binary firmware.bin
```

Wiring (from the MKS Robin Nano V3.1 pinout):

| Function              | Pin  | Peripheral                  |
|-----------------------|------|-----------------------------|
| Hot-end thermistor    | PC1  | ADC1 (TH1)                  |
| Hot-bed thermistor    | PC0  | ADC1 (TB)                   |
| Hot-end heater (HE0)  | PE5  | TIM9_CH1 (100 Hz)           |
| Hot-bed heater (H-BED)| PA0  | TIM5_CH1 (100 Hz)           |
| Layer fan (FAN2)      | PB1  | TIM3_CH4 (100 Hz)           |
| Extra fan (FAN1)      | PC14 | GPIO, on/off (no timer)     |

**Connect the layer (part cooling) fan to FAN2**: PC14 (FAN1) has no timer channel, so it can only
be switched on and off (`M106 P1` with any power above 0 turns it fully on). FAN1 is suitable for
the hot-end heat-sink fan: it is automatically turned on while the hot-end is above 50ºC.

Thermistors: 100K NTC B3950 with a 4.7K pull-up (`HOT_END_THERM_*`/`HOT_BED_THERM_*`, overridable
in `.cargo/config.toml`). Set the steps per mm of your machine with `M92` and tune the PID constants
with `M303` before printing.

### Motion timing

Measured on the board (benchmark of 2026-11-27, X/Y steppers, flash ART on):

| Setting                                  | Default | Why                                                         |
|------------------------------------------|---------|-------------------------------------------------------------|
| `STEP_PLANNER_CLOCK_FREQUENCY` (ticker)  | 200 kHz | ~1.2 µs per tick: 24% of the CPU ticking, 29% at 600 mm/s. One step per tick at most: 2000 mm/s at 100 steps/mm, and a step interval jitter of 5 µs |
| `MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY` | 500 Hz  | ~54 µs per window. The S-curve starts are stepped within the tick quantization even at 500000 mm/s³ (at 100 Hz the first steps were off by up to 2 step periods) |
| `U_SEGMENT_QUEUE_SIZE` (step plans)      | 4       | 8 ms of steps queued at 500 Hz: no ticker stall measured up to 1000 Hz |

Both frequencies can be overridden at build time (environment variables of the same name). The
ticker cost grows linearly with its frequency and slows down every other task: 12% at 100 kHz,
31% at 250 kHz, and `motion-metrics` doubles it (43% at 200 kHz). The rest (minimum) speed is `2 · sampling frequency /
steps per mm`: 10 mm/s at 500 Hz and 100 steps/mm. `M800` (feature `motion-metrics`) and `M801`
(feature `mcu-bench`) report the costs on the board. See [MKS_perf.md](MKS_perf.md) for the full
benchmark and the other profiles.

### Board pinout

The pin map follows Marlin's `pins_MKS_ROBIN_NANO_V3_common.h`. Pins marked *reserved* are not
used by printhor yet (second extruder, runout sensors...), and are kept free for those functions.

Driver sockets (TMC2209 in UART mode, every driver at address 0). The UART is bit-banged (half
duplex) at `TRINAMIC_UART_BAUD_RATE`, 9600 by default: the TMC2209 only detects baud rates from ~9600
up, and at 19200 (Marlin's) the software UART misreads replies every few seconds:

| Socket | STEP | DIR  | EN   | UART | DIAG / end-stop | Notes                          |
|--------|------|------|------|------|-----------------|--------------------------------|
| X      | PE3  | PE2  | PE4  | PD5  | PA15            |                                |
| Y      | PE0  | PB9  | PE1  | PD7  | PD2             |                                |
| Z      | PB5  | PB4  | PB8  | PD4  | PC8             |                                |
| E0     | PD6  | PD3  | PB3  | PD9  | PC4             | PC4 is Marlin's Z max          |
| E1     | PD15 | PA1  | PA3  | PD8  | PE7             | the second extruder (`NUM_EXTRUDERS=2`, Incubation) |

Other functions:

| Function                      | Pin(s)                       | Status                          |
|-------------------------------|------------------------------|---------------------------------|
| Hot-end thermistor (TH1)      | PC1                          | `with-hot-end`                  |
| Second thermistor (TH2)       | PA2                          | the hot-end of E1 (`NUM_EXTRUDERS=2`) or the chamber (`with-chamber`): one or the other |
| Hot-bed thermistor (TB)       | PC0                          | `with-hot-bed`                  |
| Hot-end heater (HE0)          | PE5 (TIM9_CH1)               | `with-hot-end`                  |
| Second heater (HE1)           | PB0 (TIM3_CH3)               | one of: the hot-end of E1 (`NUM_EXTRUDERS=2`), the chamber heater (`with-chamber`: `M141`/`M191`), the coolant (`with-coolant`: `M7`/`M8` on, `M9` off). The build stops with a message on two of them |
| Hot-bed heater (H-BED)        | PA0 (TIM5_CH1)               | `with-hot-bed`                  |
| FAN2 / FAN1                   | PB1 (TIM3_CH4) / PC14        | `with-fan-layer` / `with-fan-extra-1` |
| BLTouch / servo header signal | PA8 (TIM1_CH1, 5 kHz)        | laser TTL input (`with-laser-or-spindle`): `M3`/`M4`/`M5`. 3.3 V logic (a 5 V-only module needs a level shifter). `with-probe` is not supported |
| Filament runout (MT_DET 1/2)  | PA4 / PE6                    | *reserved*                      |
| Power loss (PW_DET)           | PA13                         | *reserved*: it is SWDIO         |
| Power off (PW_OFF)            | PB2                          | `with-ps-on`                    |
| On-board SD card (SPI3)       | SCK PC10, MISO PC11, MOSI PC12, CS PC9 | `with-sd-card`        |
| EXP2 header (SPI1)            | SCK PA5, MISO PA6, MOSI PA7  | `with-spi`                      |
| I2C EEPROM (I2C1)             | SCL PB6, SDA PB7             | `with-eeprom`                   |
| Serial port 1 (USART1)        | TX PA9, RX PA10              | `with-serial-port-1`            |
| Serial port 2 (USART3)        | TX PB10, RX PB11             | `with-serial-port-2`            |
| USB (OTG FS)                  | PA11, PA12                   | `with-serial-usb`               |

### Settings persistence (EEPROM)

With the `with-eeprom` feature (not in the profiles: add it to the features), the on-board 24C32
(4KB) EEPROM stores the settings:

| Function   | Pin | Peripheral                                 |
|------------|-----|--------------------------------------------|
| EEPROM SCL | PB6 | I2C1 (400 kHz, DMA1 stream 6 TX / 0 RX)    |
| EEPROM SDA | PB7 | I2C1                                       |

SPI3 (SD card) RX uses DMA1 stream 2, so that stream 0 is free for I2C1.

`M500` stores the steps per unit (`M92`), max feed rates (`M203`), max accelerations (`M201`), the
starting accelerations (`M204`), the corner speed change (`M205`), the S-curve jerk (`M800`), home
offsets (`M206`), firmware retraction (`M207`/`M208`), the PID constants (`M301`/`M304`), the cold
extrusion settings (`M302`) and, when built in, the probe offset (`M851`), the motor currents
(`M907`), pressure advance (`M900`), input shaping (`M593`) and volumetric extrusion (`M200`). They
are restored at boot and with `M501`. `M502` restores the defaults (in memory: `M500` stores them).

### Run with a J-Link/SWD probe

The runner (`probe-rs`, selected by the `board` cfg) flashes behind the bootloader, at `0x0800C000`. The logs (defmt
over RTT) need the `with-defmt` feature; `DEFMT_LOG` sets their level:

```shell
DEFMT_LOG=info RUST_BACKTRACE=1 RUSTFLAGS='--cfg board="mks_robin_nano"' cargo run --release --no-default-features --features mks_robin_nano_base,with-defmt --target thumbv7em-none-eabihf --bin printhor
```


## MKS Robin Nano V1.2

STM32F103VET6: Cortex-M3 at 72 MHz **without FPU** (the motion math is soft-float, as on the SKR Mini E3), 512 KB of flash,
64 KB of RAM. Target `thumbv7m-none-eabi`. The clock is set up as Marlin and Klipper do: the 8 MHz crystal (HSE, not
bypass), PLL ×9 to 72 MHz (the maximum of the F103), APB1 36 MHz, APB2 72 MHz, ADC 12 MHz, the flash at 2 wait states with
its prefetch buffer, the HSI left on:

```shell
rustup target add thumbv7m-none-eabi
cargo build --profile release-opt --no-default-features --features mks_robin_nano_v1_2_fdm --target thumbv7m-none-eabi --bin printhor
```

Sizes as of 0.1.0 (`mks_robin_nano_v1_2_fdm`, of the 484 KB of flash behind the bootloader): 180.3 KB with `release-opt`,
190.1 KB with `--release`; 23.1 KB of static RAM, of 64 KB. The Sapphire Pro build below (Core-XY, BLTouch, Trinamic):
215 KB of flash, 25 KB of RAM.

Status: **Incubation**: it builds for FDM, CNC and laser, untested on a board yet.

### Defaults: a Two Trees Sapphire Pro

The defaults of the board are those of the machine it is in, a Two Trees Sapphire Pro, as its Klipper configuration
(`printer.cfg`): Core-XY, 235 mm on every axis, Y homing to the back, a BLTouch homing Z, the drivers on the WiFi
header (below). Every one is a build-time parameter: `firmwares/SapphirePro-mks_robin_nano_v1_2.conf` builds it
(`tools/cicd_build_firmware.sh`), and Printhor Studio imports the `printer.cfg` onto this board with no pin to change.

| Setting                         | Value                                                                  |
|---------------------------------|------------------------------------------------------------------------|
| Full steps per mm (X, Y, Z, E)  | 5, 5, 100, 25.01 (GT2 and 20T pulleys, a 2 mm lead screw, a 50:17 geared extruder) |
| Micro-steps                     | 16 on every axis, interpolated to 256 by the drivers; 8 standalone (MS1, MS2 low) |
| Top speed / acceleration        | X, Y 130 mm/s, 2500 mm/s²; Z 10 mm/s, 80 mm/s²; E 35 mm/s, 665 mm/s²    |
| Homing speed                    | X, Y 75 mm/s; Z 5 mm/s                                                 |
| Directions                      | X, Y and Z inverted (`INVERT_X_DIR`, ...), E not                       |
| End-stops                       | X and Y triggered low (`X_ENDSTOP_INVERTED`, `Y_ENDSTOP_INVERTED`); the BLTouch high |
| Probe offset / Z probe point    | (-30, -10, -1.864) mm / (82, 112)                                      |
| Corner speed change             | 8 mm/s (Klipper's `square_corner_velocity`)                            |
| Run current (X, Y, Z, E)        | 700, 700, 700, 400 mA; no hold current reduction (`TRINAMIC_HOLD_MULTIPLIER` 1) |
| PID hot-end / bed               | 13.284, 0.447, 98.636 / 69.370, 1.253, 959.913 (Klipper's, `M301`/`M304` units) |
| Hot-bed max temperature         | 130 °C                                                                 |

The thermistor pull-ups of the board are 4.7 kΩ to +3V3 (R56 TH1, R55 TB, R57 TH2; then 100 Ω in series to the pin and
10 µF to ground: schematic and BOM of the V1.2_004), the defaults of `HOT_END_THERM_PULL_UP_RESISTANCE` and
`HOT_BED_THERM_PULL_UP_RESISTANCE`. The `.conf` of the Sapphire Pro keeps the hot-end at 2 kΩ, Klipper's
`pullup_resistor` in its printer.cfg: only right if its thermistor is not a 100K 3950. Check it with `M105` at room
temperature before heating (it must read about the ambient temperature; a 100K 3950 on the board's 4.7 kΩ read with
2 kΩ shows ~46 °C at 25 °C, and a 200 °C target heats it to ~156 °C: then remove that line of the `.conf`). Klipper's
128 micro-steps (X, Y) are too many for the 40 kHz step clock: at 130 mm/s a Core-XY motor would step at 117 kHz.
`M500` keeps the changes in the EEPROM of the board (`with-eeprom`).

### Flash layout (MKS bootloader)

The firmware is linked behind the MKS bootloader, at `0x08007000` (as Marlin's `board_build.offset = 0x7000`). The
bootloader flashes `Robin_nano35.bin` or `Robin_nano43.bin` (by the display: 3.5" or 4.3") from the SD card, but **encrypted** as Marlin does (`encrypt_mks`: the bytes
320..31040 XOR a 32-byte key): Printhor Studio writes the file so. With an ST-Link/SWD probe (the SWD header of the
board), the plain binary goes to `0x08007000`:

```shell
probe-rs download --chip STM32F103VE --base-address 0x08007000 --binary-format bin firmware.bin
```

The `without-bootloader` feature of printhor links it at `0x08000000` instead (it overwrites the bootloader).

### Pinout (as Marlin's `pins_MKS_ROBIN_NANO_common.h`, a single hot-end)

| Function                    | Pin                                  |
|-----------------------------|--------------------------------------|
| X STEP / DIR / EN           | PE3 / PE2 / PE4                      |
| Y STEP / DIR / EN           | PE0 / PB9 / PE1                      |
| Z STEP / DIR / EN           | PB5 / PB4 / PB8                      |
| E0 STEP / DIR / EN          | PD6 / PD3 / PB3                      |
| End-stops X / Y / Z- / Z+   | PA15 / PA12 / PA11 / PC4 (E): pulled up, but Z+ pulled down |
| Hot-end heater (HEATER1)    | PC3: no timer, a software PWM (10 Hz)|
| Hot-bed heater              | PA0 (TIM5_CH1)                       |
| Layer fan (FAN, Marlin's FAN0) | PB1 (TIM3_CH4)                    |
| Hot-end fan (the extra fan) or coolant (HEATER2, Marlin's FAN1) | PB0 (TIM3_CH3): one or the other |
| Thermistors TH1 / TB1       | PC1 / PC0 (ADC1)                     |
| BLTouch servo / laser TTL   | PA8 (TIM1_CH1): one or the other     |
| PS-ON (MKS PWC, PW_OFF)     | PB2                                  |
| USB port (CH340): serial port 1 or serial USB | USART3: PB10 TX, PB11 RX: `with-serial-port-1` or `with-serial-usb` |
| EEPROM (AT24C16, U4, 2 KB)  | I2C1: PB6 SCL, PB7 SDA (4.7K pull-ups R17, R18), 100 kHz, DMA1 CH6 TX / CH7 RX: `with-eeprom` |
| Serial port 2 (WiFi header) | USART1: PA9 TX, PA10 RX              |
| SD card (micro SD slot)     | SDIO: CK PC12, CMD PD2, D0-D3 PC8-PC11 |
| Display reset / backlight   | PC6 / PD13: held low (the display off) |

JTAG is turned off at boot (SWD stays): PA15, PB3 and PB4 are JTAG pins after the reset. The X and Y end-stops of the
Sapphire Pro pull the line low when triggered, and the BLTouch on Z- has an open-drain output: the inputs are pulled
up. Check them with `M119` before the first homing (`X_ENDSTOP_INVERTED`, `Y_ENDSTOP_INVERTED` and
`Z_ENDSTOP_INVERTED` change the level that triggers).

The hot-end fan (PB0, `with-fan-extra-1`, in `mks_robin_nano_v1_2_fdm`) works as Klipper's `heater_fan` and Marlin's
`E0_AUTO_FAN`: it runs while the hot-end heats (a target) or is at or above `HOT_END_FAN_TEMP` (50 °C), at
`HOT_END_FAN_POWER` (100 %), and at full power on a fault or `M112`. `M106 P1` can raise it, not lower it.

The touch screen (FSMC) is not driven: printhor holds it in reset with its backlight off (PC6 and PD13 low), as the
`static_digital_output` of the Sapphire Pro's Klipper configuration.

### SD card (SDIO)

The SD card is on the SDIO of the MCU, not on SPI: `with-sd-card` (and `with-print-job`) go with `sd-card-uses-sdio`
(`mks_robin_nano_v1_2_base` has them; Printhor Studio picks the bus of the board by itself). The SD protocol
(identification, CSD, bus width, SDSC/SDHC addressing) is the one of the [`sdio`](https://crates.io/crates/sdio) crate
(embassy-rs), through its `MmcBus` trait; the board provides the transport (`board_stm32f1/io.rs`, `F1SdioBus`):
embassy-stm32 does not drive the F103 SDIO (it does not pair it with its DMA channel), and the F103 SDIO has its
hardware flow control broken (errata ES0340), so the FIFO is filled and drained by polling, on 4 data lines at
`SDIO_FREQUENCY` (2.4 MHz by default, ~1.2 MB/s: far more than a print job reads, and slow enough for the polling).
The card is identified at 400 kHz on the first access (`M21`, a print job) and again when it is replaced. FAT volumes
as on the other boards.

### TMC2208 / TMC2209 in UART mode (`with-trinamic`)

The driver sockets of the V1.2 have no UART line (the drivers run standalone, their microsteps set by the jumpers under
the sockets). For `with-trinamic`, the PDN_UART pin of each driver is wired to the WiFi header, as the Two Trees
Sapphire Pro does; printhor talks to each one on its own wire (single-wire software UART at 9600 baud,
`TRINAMIC_UART_BAUD_RATE`, every driver at address 0: MS1 and MS2 low, no jumpers):

| Driver | Pin  | WiFi header                                     |
|--------|------|-------------------------------------------------|
| X      | PA10 | RX (USART1)                                     |
| Y      | PA9  | TX (USART1)                                     |
| Z      | PC7  | WIFI_IO1                                        |
| E0     | PC13 | WIFI_IO0                                        |

The serial port 2 (USART1) is on the same pins: `with-trinamic` and `with-serial-port-2` do not build together. PC13
sinks 3 mA at most and switches slowly (it is in the backup domain): enough for a 9600 baud UART. TMC2208 and TMC2209
take the same set-up (the registers printhor writes and reads back are the same; StallGuard, which only the TMC2209
has, is not used). The run currents are set at boot (`TRINAMIC_RUN_CURRENT_MA`, `M907` at runtime). Other pins need a
change in `board_stm32f1/mod.rs`.

The USB port is a CH340 on USART3, not the native USB of the MCU (its pins, PA11 and PA12, are end-stops here): as the
serial port 1 (`with-serial-port-1`, the default) or under the name of the USB port (`with-serial-usb`, at
`SERIAL_USB_BAUD_RATE`), one or the other. The settings (`M500`) go to the AT24C16 of the board, as Marlin's I2C EEPROM.

Not available (the build stops with a message): SPI, I2C for other devices (`with-i2c`), and the parallel (FSMC) touch
screen, which printhor does not drive. The second extruder (E1, `NUM_EXTRUDERS` 2) and the chamber (`with-chamber`) are
not supported yet.
Marlin's SD detect (PD12), beeper (PC5), the WiFi reset (PA5) and SPI flash (SPI2, PB12-PB15) are not used.
