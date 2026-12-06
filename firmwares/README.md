# Firmware builds

Each `*.conf` file here describes one compiled firmware. The
[Firmwares workflow](../.github/workflows/firmwares.yml) builds every one of them with
`tools/cicd_build_firmware.sh` into `<FRAME>-<BOARD>-<VERSION>[-beta|-dev]`:

- `.bin`: the binary image, from the application base of the board (what Printhor Studio flashes,
  placed at that base from its catalog; no ELF is published);
- `.txt`: version, channel, commit, toolchain, size, static RAM, SHA-256, the enabled features, the build-time
  parameters and the full command line that reproduces it (Studio rebuilds its configuration from it);
- `.json`: its entry in the index of published builds.

The `.txt` (`Purpose:`) and the `.json` (`purpose`) tell the purpose of the machine. The builds
published before it was recorded do not: Printhor Studio takes them as FDM 3D printers.

The channel follows a segment of the branch name (`beta/0.0.6` → beta, `release/0.0.6` → final,
`dev/0.0.5` → dev; no other branch, `main` included, publishes; the rule:
`tools/cicd_build_firmware.sh --channel <branch>`), and the builds are
published to the `firmware-builds` branch, where Printhor Studio finds them ("Use a prebuilt
firmware"). The whole process: [releasing.md](../releasing.md).

## Format

One `KEY=VALUE` per line, no quotes, `#` for comments:

| Key        | Meaning                                                    |
|------------|------------------------------------------------------------|
| `FRAME`    | Machine / frame name (first part of the file name)         |
| `BOARD`    | Board id of the studio catalog (second part of the name)   |
| `PURPOSE`  | What the machine does, as Printhor Studio's purpose id: `fdm`, `cnc`, `laser`, `robot` or `robot-arm` (required; Studio filters the builds by it) |
| `TARGET`   | Rust target triple, e.g. `thumbv6m-none-eabi`              |
| `PROFILE`  | Cargo profile (default `release-opt`)                      |
| `FEATURES` | Comma separated cargo features (`--no-default-features`)   |

Any other key is a build-time parameter passed in the environment (e.g. `DEFAULT_MAX_ACCEL_PS_X`).
The build fails if a parameter is not read anywhere in the sources, so a typo never falls back
silently to the board default.

## Local build

```shell
tools/cicd_build_firmware.sh firmwares/P3Steel-skr_mini_e3_v3.conf   # writes dist/
```
