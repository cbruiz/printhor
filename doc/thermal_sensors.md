# The thermal sensors

The hot-end and the hot-bed (`with-hot-end`, `with-hot-bed`) read an NTC thermistor through the ADC
of the MCU. Only thermistors are supported as of now.

## The circuit and the conversion

The usual circuit is a pull-up resistor between the ADC reference (+3.3 V) and the ADC pin, and
the thermistor between the ADC pin and ground. The pull-up is a resistor of the board (4.7 kΩ on
most of them), not the internal pull-up of the MCU: an analog input has none (and an internal
pull-up, 30-50 kΩ, would be far too imprecise). With a 12-bit sample `s` (0-4095):

```text
R = R_pullup · s / (4095 − s)                         (the thermistor resistance)
T = 1 / (ln(R / R_nominal) / β + 1 / 298.15) − 273.15  (the β equation, ºC)
```

The resistance is **ratiometric**: the pull-up is fed from the same reference as the ADC, so the
reference voltage cancels out and no voltage calibration is involved. The temperature is the β
form (a simplified Steinhart–Hart equation) with the nominal resistance at 25 ºC (298.15 K).

A sample out of the 12-bit range gives NaN, which is a sensor error (see
the protections below). An open thermistor reads close to the reference (a very high
resistance, a very low temperature), which `MINTEMP` catches while heating.

## Configuration

Three build-time parameters per sensor, set by environment variables (the `[env]` section of
`.cargo/config.toml`, or the shell):

| Variable | Meaning | Default in the board code | Repository `.cargo/config.toml` |
|---|---|---|---|
| `HOT_END_THERM_PULL_UP_RESISTANCE`, `HOT_BED_THERM_PULL_UP_RESISTANCE` | Pull-up resistance of the sensor circuit (Ω), from the board schematic | 4700 from the schematic on the MKS Robin Nano V1.2 (R56, R55), the SKR Mini E3 V3 (R17, R18) and the SKR Pico (R25, R11); 4685 on the others | not set: the board's |
| `HOT_END_THERM_NOMINAL_RESISTANCE`, `HOT_BED_THERM_NOMINAL_RESISTANCE` | Thermistor resistance at 25 ºC (Ω), from its datasheet | 100000 | 100000 |
| `HOT_END_THERM_BETA`, `HOT_BED_THERM_BETA` | β of the thermistor, from its datasheet | 3950 | 3950 |

The pull-up is the board's: the repository configuration leaves it to each board crate (until
2026-12 it set 4685 Ω for every board; the MKS Robin Nano V1.2, the SKR Mini E3 V3 and the SKR Pico
have their schematic's 4.7 kΩ, the others keep 4685 Ω as their own default). For instance, for a 2 kΩ pull-up and an NTC 10k 3950:

```text
HOT_END_THERM_PULL_UP_RESISTANCE=2000 HOT_END_THERM_NOMINAL_RESISTANCE=10000 cargo build [...]
```

Cargo does not rebuild when one of these variables changes: touch the board `mod.rs` (or use
another target directory) after changing them.

## Calibration

If the measured **resistance** is right and the nominal resistance and β match the thermistor, the
temperature is right. To check the resistance path:

1. Connect a known resistor (1 kΩ, for instance) to the sensor pins instead of the thermistor.
2. Send `M105`. In a build without `marlin-compat`, the report includes the measured resistance of
   each sensor (`TZ` for the hot-end, `BZ` for the bed):

   ```text
   > M105
   ok T:X.XX /0.00 T@:0.00 TZ:1000.00 B:Y.YY /0.00 B@:0.00 BZ:1000.00
   ```

   The `*_fdm` profiles of the SKR Mini E3 and the SKR Pico enable `marlin-compat` (the hosts and
   the TFTs expect the plain Marlin report), so `TZ`/`BZ` are not shown: build without it to
   calibrate.
3. If the reading is off, compute the real pull-up from the voltage at the ADC pin (measured with a
   multimeter, `Vadc`) and the known resistor:

   ```text
   R_pullup = 1000 · (3.3 − Vadc) / Vadc
   ```

   and set it in `HOT_*_THERM_PULL_UP_RESISTANCE`.

## Sampling per board

Each board averages several conversions per reading (every 500 ms per heater):

| Board | Sampling |
|---|---|
| SKR Mini E3 V3 (STM32G0) | 16× hardware oversampling, 160.5 cycles sample time, DMA (no busy wait) |
| MKS Robin Nano V3 (STM32F4) | 8 blocking reads averaged, 480 cycles sample time |
| SKR Pico V1 (RP2040) | 16 conversions averaged |
| Nucleo-L476RG | 247.5 cycles sample time |
| Native simulator | A thermal model of each heater, read through the same thermistor equations |

## Protections

Every heater is supervised (constants of `HwiContract`, overridable by each board):

| Protection | Hot-end | Hot-bed | Fault |
|---|---|---|---|
| MAXTEMP: the reading reaches the maximum | 310 ºC | 150 ºC | `MAXTEMP triggered` |
| MINTEMP: the reading is below the minimum while heating | 5 ºC | 5 ºC | `MINTEMP triggered` |
| Sensor error: the reading is not a number while heating | | | `Temperature sensor error` |
| Heating watch: while heating, it must rise this much every period | 2 ºC / 20 s | 2 ºC / 60 s | `Heating failed` |
| Thermal runaway: once reached, it may not stay below `target − hysteresis` longer than the period | 4 ºC / 40 s | 2 ºC / 20 s | `Thermal Runaway` |
| Target reached (`M109`/`M190` complete) within | 3 ºC | 2 ºC | |

Targets above `MAX_TEMP − 15` ºC are refused (`Target temperature too high`). Below 170 ºC
(`EXTRUDE_MIN_TEMP`, `M302` changes it) the moves are executed without their extrusion
(`echo: cold extrusion prevented`).

On a fault the heater is shut down and latched, and `SYS_ALARM` halts the machine: every heater
off, the motion discarded, the steppers disabled, and the hosts get `Error:<fault>` followed by
`Error:Printer halted. kill() called!`. `M999` clears the fault and the alarm (the position is lost:
homing is required).

## Control

A PID in Marlin units (output 0-255; `M301` for the hot-end, `M304` for the bed) with the
derivative on the measurement and anti-windup, updated every 500 ms. Farther than 10 ºC from the
target the heater runs full on or off. Defaults: hot-end Kp 21.73, Ki 1.54, Kd 76.55; bed Kp 462.1,
Ki 85.47, Kd 624.59. Tune them with `M303` (relay autotune) and store them with `M500`: see
[PID_AUTOTUNE.md](https://github.com/cbruiz/printhor/blob/main/doc/PID_AUTOTUNE.md).
