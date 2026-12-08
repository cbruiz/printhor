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

`M802` reports, for each sensor, the resistance, the temperature, the model, and what the ADC
measured: the averaged sample (`adc:`, 0-4095), its voltage at the ADC pin (`vadc:`, mV) and the
reference of the ADC (its full scale, mV). The reference is `vref:` when the board measured it
(its internal reference against the factory calibration, once at boot) and `vnom:` when it is the
nominal one of the board (`*_ADC_V_REF_DEFAULT_MV`):

```text
> M802
echo:M802 T R:111945.00 C:22.48 R25:100000.00 beta:3950.00 pullup:4700.00 adc:3930 vadc:3141 vref:3273
```

The voltages are for checking the circuit with a multimeter: the resistance and the temperature do
not depend on them.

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
temperature is right. The only part of the circuit that belongs to the board is the pull-up: a
wrong value shifts every temperature (more when hot). Read the thermistors cold (`M802`), then
measure one of these with a multimeter:

| Measurement | How | The real resistance `R'` |
|---|---|---|
| The resistance of the thermistor, unplugged (the most precise) | Board off, right after the reading, holding the plug (not the bead) | measured |
| The voltage at the thermistor `V`, plugged in | From GND to the signal pin of the thermistor connector; then the 3.3 V supply `Vs` with the same multimeter (its gain error cancels out) | `R_pullup · V / (Vs − V)` |
| The 3.3 V supply | From GND to a 3.3 V pin | only a check of `vref:` against the multimeter (ratiometric: the supply alone changes nothing) |

The pull-up that reads it is `R_pullup · R' / R` (`R` the resistance `M802` reported). At room
temperature a 100 kΩ thermistor is far above the 4.7 kΩ pull-up: `Vs − V` is about 0.15 V, so each
10 mV of error in it are about 7 % of resistance (1.5 ºC). That is why the voltage needs the supply
measured too, and why the resistance is the most precise.

Printhor Studio does this calculation: Verify > Heaters, *Adjust the resistances*. It says whether
the difference is within the accuracy of the measurement or the 1 % of the resistor (keep it),
shows the temperature that reads 200 ºC today, and sets the pull-up in the configuration (for one
heater, or for every heater with the same pull-up) for the next build.

To check the resistance path with a known resistor instead:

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
   `M802` reports it in every build (`marlin-compat` included).
3. If the reading is off, compute the real pull-up from the voltage at the ADC pin (`Vadc`) and the
   3.3 V supply (`Vs`), both measured with the same multimeter, and the known resistor:

   ```text
   R_pullup = 1000 · (Vs − Vadc) / Vadc
   ```

   and set it in `HOT_*_THERM_PULL_UP_RESISTANCE`.

## Sampling per board

Each board averages several conversions per reading (every 500 ms per heater), rounded, and waits
for each conversion asynchronously (no busy wait: the other tasks run meanwhile):

| Board | Sampling | Waits on | Reference (`M802`) |
|---|---|---|---|
| SKR Mini E3 V3 (STM32G0) | 16× hardware oversampling, 160.5 cycles sample time | DMA | measured: VREFINT, factory calibration at 3.0 V |
| Nucleo-L476RG (STM32L4) | 16× hardware oversampling, 247.5 cycles sample time | DMA | measured: VREFINT, factory calibration at 3.0 V |
| MKS Robin Nano V3.1, Nucleo-F410RB (STM32F4) | 16 conversions averaged, 480 cycles sample time | the end-of-conversion interrupt | measured: VREFINT, factory calibration at 3.3 V |
| MKS Robin Nano V1.2 (STM32F103) | 16 conversions averaged, 239.5 cycles sample time | the end-of-conversion interrupt | nominal (the F1 has no VREFINT calibration) |
| SKR Pico V1 (RP2040) | 16 conversions averaged | the ADC FIFO interrupt | nominal (no internal reference) |
| Native simulator | A thermal model of each heater, read through the same thermistor equations | - | measured (3.3 V) |

## Protections

Every heater is supervised (constants of `HwiContract`, overridable by each board):

| Protection | Hot-end | Hot-bed | Fault |
|---|---|---|---|
| MAXTEMP: the reading reaches the maximum (`HOT_END_MAX_TEMP`, `HOT_BED_MAX_TEMP`) | 310 ºC | 150 ºC (130 ºC on the MKS Robin Nano V1.2) | `MAXTEMP triggered` |
| MINTEMP: the reading is below the minimum while heating | 5 ºC | 5 ºC | `MINTEMP triggered` |
| Sensor error: the reading is not a number while heating | | | `Temperature sensor error` |
| Heating watch: while heating, it must rise this much every period | 2 ºC / 20 s | 2 ºC / 60 s | `Heating failed` |
| Thermal runaway: once reached, it may not stay below `target − hysteresis` longer than the period | 4 ºC / 40 s | 2 ºC / 20 s | `Thermal Runaway` |
| Target reached (`M109`/`M190` complete) within | 3 ºC | 2 ºC | |

The chamber has a MAXTEMP of its own, 80 ºC (`CHAMBER_MAX_TEMP`). The three maximums are build-time
parameters (environment variables, as in `.cargo/config.toml`): lower `HOT_END_MAX_TEMP` for a
hot-end lined with PTFE, raise it only for an all-metal one with a sensor rated for it. Printhor
Studio sets them in the Heaters panel and takes the limits of its tests from them.

Targets above `MAX_TEMP − 15` ºC are refused (`Target temperature too high`). Below 170 ºC
(`EXTRUDE_MIN_TEMP`, `M302` changes it) the moves are executed without their extrusion
(`echo: cold extrusion prevented`).

On a fault the heater is shut down and latched, and `SYS_ALARM` halts the machine: every heater
off, the motion discarded, the steppers disabled, and the hosts get `Error:<fault>` followed by
`Error:Printer halted. kill() called!`. `M999` clears the fault and the alarm (the position is lost:
homing is required).

## Control

A PID in Marlin units (output 0-255; `M301` for the hot-end, `M304` for the bed, `M309` for the
chamber) with the derivative on the measurement and anti-windup, updated every 500 ms. Farther than
10 ºC from the target the heater runs full on or off. Defaults: hot-end Kp 21.73, Ki 1.54, Kd 76.55;
bed Kp 462.1, Ki 85.47, Kd 624.59; chamber Kp 37.04, Ki 1.40, Kd 655.17. Tune them with `M303`
(relay autotune) and store them with `M500`: see
[PID_AUTOTUNE.md](https://github.com/cbruiz/printhor/blob/main/doc/PID_AUTOTUNE.md).

The defaults are build-time parameters: `HOT_END_PID_KP`, `HOT_END_PID_KI`, `HOT_END_PID_KD`, and
`HOT_BED_PID_*` and `CHAMBER_PID_*` alike (a board may have its own: the MKS Robin Nano V1.2 takes
the Sapphire Pro's). A PID stored with `M500` prevails over them at boot; `M502` restores them.

With more than one extruder (`NUM_EXTRUDERS`), the hot-ends T1 to T3 have a thermistor and a PID of
their own: `HOT_END_1_THERM_BETA`, `HOT_END_1_THERM_NOMINAL_RESISTANCE`,
`HOT_END_1_THERM_PULL_UP_RESISTANCE`, `HOT_END_1_PID_KP`, `HOT_END_1_PID_KI`, `HOT_END_1_PID_KD`
(and `HOT_END_2_*`, `HOT_END_3_*`). Not set (negative, the default), each takes the value of the
first hot-end; the hot-ends past T3 take those of the first one. Their limits (`HOT_END_MAX_TEMP`...)
are those of the first one. At runtime, `M301 E<n>` and `M303 E<n>`.

Printhor Studio edits all of them in Parameters, Heaters and thermistors (a column for each heater
of the build), and its PID autotune (Verify and adjust) sets the result there too.
