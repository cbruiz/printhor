# User guide

How to build, flash, configure and calibrate printhor on a supported board, and what to do when
something goes wrong. Printhor speaks G-code over USB (and UARTs) like Marlin: any host (OctoPrint,
Pronterface, a slicer's sender, a BTT TFT with `marlin-compat`) can drive it. The supported G-codes
are listed in the [root README](../README.md#gcode-compliance).

# Compiling and flashing

Install the toolchain first (Rust >= 1.99, the embedded targets, `cargo-binutils` and, for the
boards flashed with a probe, `probe-rs`): see [Compiling](../README.md#compiling) in the root README.
Every board build uses `--no-default-features` and a board, usually through a board profile:
`<board>_base` is the board with its usual options, and the `*_fdm` profiles add the heaters and
fans of a printer. [Printhor Studio](../printhor-studio/README.md) builds any other configuration,
or flashes a published one ("Use a prebuilt firmware").

| Board | Profile | Flashing | Instructions |
|---|---|---|---|
| BTT SKR Mini E3 V3.0 | `skr_mini_e3_v3_base` + `cartessian-fdm` and options (or the published `firmwares/P3Steel-skr_mini_e3_v3.conf`) | `firmware.bin` on the SD card (behind the BTT bootloader), or `probe-rs` | [README](../hwi-boards/printhor-hwi_skr_mini_e3/README.md) |
| MKS Robin Nano V3.1 | `mks_robin_nano_fdm` | `firmware.bin` on the SD card (behind the MKS bootloader, at `0x0800C000`), or `probe-rs` | [README](../hwi-boards/printhor-hwi_mks_robin_nano/README.md) |
| MKS Robin Nano V1.2 | `mks_robin_nano_v1_2_fdm` | `Robin_nano35.bin` / `Robin_nano43.bin` on the SD card (behind the MKS bootloader, at `0x08007000`, encrypted as Marlin's), or `probe-rs` | [README](../hwi-boards/printhor-hwi_mks_robin_nano/README.md#mks-robin-nano-v12) |
| BTT SKR Pico V1.0 | `skr_pico_v1_fdm` | USB, no probe: `flash-picotool.sh` (BOOTSEL by hand only the first time) | [README](../hwi-boards/printhor-hwi_rp_2040/README.md#btt-skr-pico-v10) |
| Nucleo-64 F410RB / L476RG + CNC Shield | `nucleo64-f410rb_base` / `nucleo64-l476rg_base` + a machine profile (e.g. `cartessian-cnc`) | `cargo run` through the on-board ST-LINK (`probe-rs`) | [README](../hwi-boards/printhor-hwi_nucleo_64_arduino_cnc_hat/README.md) |
| Raspberry Pi Pico | `rp-2040_base` | As the SKR Pico | [README](../hwi-boards/printhor-hwi_rp_2040/README.md) |

For instance, the SD card image of an SKR Mini E3 V3.0 as an FDM printer, with the look-ahead
chaining, the TMC2209 drivers and the settings in its EEPROM (`release-opt`, the profile of the
published firmwares):

```shell
cargo objcopy --profile release-opt --no-default-features \
  --features skr_mini_e3_v3_base,cartessian-fdm,with-motion-chaining,with-trinamic,with-eeprom \
  --target thumbv6m-none-eabi --bin printhor -- -O binary firmware.bin
```

A published configuration (`firmwares/*.conf`: the features and the build-time parameters of a
machine) is built into `dist/` with `tools/cicd_build_firmware.sh firmwares/<name>.conf`.

Copy `firmware.bin` to the SD card, insert it and power the board on: the bootloader flashes it.

## Build-time configuration

Some parameters are fixed at build time through environment variables (the `[env]` section of
`.cargo/config.toml`, or the shell): the thermistors, the step ticker and sampling frequencies, the
motor directions, the homing parameters, the machine name... Each board README lists its own.
Cargo does not rebuild when one of them changes: touch the board `mod.rs` (or build into another
`--target-dir`) after changing them. The ones common to every board (`INVERT_X_DIR`...
`INVERT_E_DIR`, `X_HOME_TO_MAX`, `Y_HOME_TO_MAX`) are read by `printhor-hwa-common`: touch
`printhor-hwa-common/src/contract.rs` for them.

Everything else (steps per mm, speeds, accelerations, offsets, PID constants...) can be changed at
run time and stored, see below.

### Several extruders (Incubation)

`NUM_EXTRUDERS` (1 by default) is the number of extruders: an E motor and a hot-end each. It needs
a board with the drivers and heaters for them: the MKS Robin Nano V3.1 drives 2 (E1, with its
hot-end on HE1 and TH2, so neither the chamber nor the coolant), the native simulator 4; the other
boards stop the build with a message. Unlike the other parameters, cargo rebuilds when it changes.

- `T0`, `T1`...: the extruder that extrudes from now on (after the queued moves).
- `M104`/`M109` `T<n>`: the temperature of a hot-end (the active one without `T`); `M301 E<n>` its
  PID, `M303 E<n>` its autotune; `M105` reports every hot-end (`T0:`, `T1:`..., as Marlin).
- Shared by every extruder: the position, the flow (`M221`), the pressure advance (`M900`) and the
  firmware retraction (`M207`). The nozzle offsets are left to the slicer, as are the purge and the
  wipe of a tool change (its tool change G-code).

# Settings

With `with-eeprom` the settings survive a reset: in the I2C EEPROM of the SKR Mini E3 V3 and the
MKS Robin Nano V3.1, or in the flash of the SKR Pico (on in its profiles). Not implemented yet on
the MKS Robin Nano V1.2 and the Nucleo-64 boards (the build stops with a message):

| Command | Effect |
|---|---|
| `M503` | Report the current settings, one line per setting |
| `M500` | Store the current settings |
| `M501` | Restore the stored settings (also done at boot) |
| `M502` | Load the firmware defaults (in memory only: `M500` stores them) |

What is stored: steps per unit (`M92`), max feed rates (`M203`), max accelerations (`M201`), the
starting accelerations (`M204`), the corner speed change (`M205 X Y`, Marlin's classic jerk), the
S-curve jerk (`M800`), home offsets (`M206`), firmware retraction (`M207`/`M208`), PID constants
(`M301`/`M304`; `M301 E<n>` of every hot-end, `M309` of the chamber), cold extrusion (`M302`), and,
when built in, the probe offset (`M851`), the motor
currents (`M907`), pressure advance (`M900`), input shaping (`M593`) and volumetric extrusion
(`M200`).

The steps per unit are stored as the **full steps** of the motors (`M92` divided by the
micro-steps), unlike Marlin, which stores the micro-steps: a firmware built with other micro-steps
(`DEFAULT_MICRO_STEPS_PER_AXIS`) keeps the distances, and `M503` reports `M92` with the new
micro-steps.

The stored image carries a format version: settings stored by a firmware with another format (or
other features) are not restored, the defaults are kept. After such an upgrade, set them again and
`M500`.

To go back to the defaults: `M502` then `M500`.

# Calibration

A typical order for a printer:

1. **Directions and end-stops**. Move each axis a little (`G91`, `G1 X5`, `G90`) after `G92 X0 Y0 Z0`
   and check its direction (`INVERT_*_DIR` at build time otherwise): `X+` moves the head to the
   right, `Z+` the nozzle away from the bed and `Y+` the nozzle towards the back of the bed, so on a
   moving bed printer (bed slinger) `Y+` brings the **bed towards you**. Check the end-stops with
   `M119`. Then home with `G28`. X and Y are homed towards their minimum unless built with
   `X_HOME_TO_MAX=true` / `Y_HOME_TO_MAX=true` (end-stops at the maximum, e.g. a Voron). The side of
   an end-stop is where the tool is when it triggers: the usual Y end-stop of a bed slinger triggers
   with the bed at the back, the nozzle over the front edge of the bed, which is the minimum. A
   `G28` that runs away from an end-stop is an inverted motor (`INVERT_*_DIR`), never a reason to
   switch the end-stop to the other side, which would mirror the axis (see
   [the coordinate system](COORDINATE_SYSTEM.md#motor-direction-or-end-stop-side)). On Core-XY
   the end-stops are head axes and `INVERT_X_DIR`/`INVERT_Y_DIR` invert the motors A (`X + Y`) and B
   (`X − Y`): the table of `printhor-hwa-common/src/kinematics/core_xy.rs` tells which one to
   invert (or to swap them) from where `G1 X10` takes the head.
2. **Steps per mm**. Command a known move, measure it, and correct: `new = current · commanded /
   measured`. Set it with `M92` (e.g. `M92 E415`) and store it with `M500`.
3. **Thermistors**. Compare the reading with a reference thermometer at room temperature; see
   [thermal_sensors.md](thermal_sensors.md) for the circuit parameters and how to check the measured
   resistance.
4. **PID**. `M303 E0 S210 C8 U1` (hot-end) or `M303 E-1 S60 C8 U1` (bed), then `M500`. See
   [PID_AUTOTUNE.md](PID_AUTOTUNE.md).
5. **Probe** (`with-probe`). Set its offset with `M851` and test it with `G30` (it raises Z only up
   to `PROBE_DEPLOY_CLEARANCE_MM` above the bed, never from there: a series of `G30` goes from one
   point to the next at that height). With
   `with-mesh-leveling`, `G28` + `G29` probes the bed mesh and `M500` keeps it; start the prints
   with `G28` + `M420 S1` (or a new `G29`). See [MESH_LEVELING.md](MESH_LEVELING.md).
6. **Input shaping** (`with-input-shaping`). `M593 F<Hz> D<damping>` with the resonance of the frame.
   See [INPUT_SHAPING.md](INPUT_SHAPING.md).
7. **Pressure advance** (`with-pressure-advance`). Print a test pattern and set `M900 K<seconds>`.
   See [PRESSURE_ADVANCE.md](PRESSURE_ADVANCE.md).
8. **Laser engraving** (`with-laser-or-spindle`). Engrave with `M4` (dynamic power: the power follows the speed,
   so every millimeter receives the same energy through the corners); `M3` keeps the power constant
   and burns the slow parts darker. Check a job before engraving it with `laser_plot` (see the
   [developers guide](developers_guide.md#tools)): it simulates it and plots the energy per mm along
   the path. On an FDM printer the laser (or the spindle) is one more tool, `T1` with one extruder:
   selected, the G-code positions are those of its tip, offset from the probe by `M218 T1 X Y Z`
   (from the nozzle without a probe; stored with `M500`; `T0` switches it off and selects the
   nozzle again). See
   [COORDINATE_SYSTEM.md](COORDINATE_SYSTEM.md#4b-the-laserspindle-tool-of-an-fdm-machine).
   The focus height: the **Laser focus height** test of Printhor Studio (Calibration tests) burns a
   row of short cuts at the origin or at the center of the bed, each with the focus at a Z offset
   from the surface of the material (its thickness). The thinnest, sharpest cut corrects the height
   of the tool, so that the G-code Z is the height of the focus: `M218 Z` of the laser of an FDM
   printer, `M851 Z` of a laser engraver with a probe, `M206 Z` without one (then `M500`).
   Then the power: the **Laser power** test burns a row of small squares with the focus on the
   surface, each at a power. To cut, the first square that falls out of the sheet; to engrave, the
   one with the mark wanted: its power at that speed goes to the CAM (no setting of the firmware).
   On a 3D printer with a laser, the **Laser cut on a print** test prints rectangles a few layers
   high (solid, zig-zag lines) and cuts on each a circle with two orthogonal diameters, its focus on
   the top of the print, each at a power: how many layers each cut goes through gives the power that
   cuts only one layer, or several. The eyes beside the title of each test draw what it makes in the
   3D schematic: one eye its single result, two its row of results, even before it can be printed
   (not connected, out of the reach of the laser, a feature the build lacks). A button that cannot
   be used says why when the pointer rests on it.
9. **CNC: planes and coolant**. The arcs (`G2`/`G3`) follow the plane selected with `G17` (XY, the
   default), `G18` (ZX: center offsets `K`/`I`) or `G19` (YZ: `J`/`K`), as LinuxCNC and GRBL. With
   `with-coolant` (off by default), `M7` (mist) and `M8` (flood) switch on a power output, `M9` off,
   queued with the motion: on the SKR Mini E3 V3 FAN2 (PB15), on the SKR Pico FAN3 (GPIO20), on the
   MKS Robin Nano V3.1 HE1 (PB0), on the Nucleo-64 boards the coolant enable of the CNC shield (A3:
   PB0). Drive the pump or the valve through a relay when it is not a 24 V
   load the output can switch. A quick stop (`M410`) or an emergency stop turns it off.

The motion itself (the S-curve profile, the jerk, the corners) is described in
[MOTION_PROFILE.md](MOTION_PROFILE.md).

# Troubleshooting

**`echo: Printer halted. Send M999 to resume`** (or `Error:Printer halted. kill() called!`).
The machine is in alarm mode: a heater fault (the `Error:` line before names it: `MAXTEMP
triggered`, `Thermal Runaway`, `Heating failed`...), an `M112`, a failed homing, or the drivers never
became ready. Fix the cause, then `M999`, then home again (`G28`). See
[thermal_sensors.md](thermal_sensors.md#protections) for the heater protections.

**Stopping the machine.** `M410` (quick stop: the motion stops where it is, the queued moves and the
laser or spindle off) and `M112` (emergency stop: alarm mode, heaters and drivers off) act at once,
also while the firmware waits to answer a command: a move waiting for room in a full motion queue
(a host that does not wait for the `ok`, the segments of an arc), a probing. As in Marlin, the moves
of that command not queued yet are discarded; the lines sent after the stop run normally.

**Moves fail with `HomingRequired`** (or `echo: Resumed. Homing (G28) is required`). The position is
unknown: after boot, `M112`, `M999` or a lost power. Home with `G28` (or set the position with `G92`
when you know it).

**`echo: TMC drivers not configured: ...`** (or `Error:TMC drivers not configured` after `M80`). The
TMC drivers do not answer: usually the motor power (VM)
is off, since the drivers are only configured once powered (the firmware keeps retrying), or their
UART is miswired. With `with-ps-on`, `M80` powers the machine and retries. The moves wait for the
drivers and fail if they never get ready.

**`echo: cold extrusion prevented`**. The hot-end is below the minimum extrusion temperature
(170 ºC by default): the move runs without extruding. Heat up first, or `M302 S<temp>` / `M302 P1`.

**`Heating failed` or `Thermal Runaway` with a good heater**. The PID constants are not tuned for
the machine (run `M303`) or the heater is slower than the watch period of the board (bed: 2 ºC per
60 s).

**Wrong temperatures**. Check the pull-up, the nominal resistance and β of the thermistor:
[thermal_sensors.md](thermal_sensors.md).

**The USB port does not show up after flashing with a probe**. After a `probe-rs download` and a
reset, the USB device sometimes does not enumerate although the firmware runs. Power-cycle the
board (or flash with `probe-rs run`).

**SKR Pico: `M500` stops the motion for a moment**. Its settings live in the flash: while a sector is
written (~50 ms, up to ~400 ms) the code can not run, so the steps and the USB stop. Store the
settings with the machine idle, never during a job.

**SKR Pico: `picotool erase -r` left the board unresponsive**. The RP2040 ROM stopped answering
until a RESET. Do not use it: clear the settings with `M502` and `M500` instead.

**Short-segment curves run slower than programmed**. The planner needs a few milliseconds per move:
on dense curves the throughput slowdown lowers the speed so that the motion stays fluid. The limits
measured on each board are in its `*_perf.md` (e.g.
[SKR_perf.md](../hwi-boards/printhor-hwi_skr_mini_e3/SKR_perf.md),
[MKS_perf.md](../hwi-boards/printhor-hwi_mks_robin_nano/MKS_perf.md),
[SKR_PICO_perf.md](../hwi-boards/printhor-hwi_rp_2040/SKR_PICO_perf.md)).

**A build-time change has no effect**. Cargo does not track the environment variables of
`.cargo/config.toml`: touch the board `mod.rs` and build again.
