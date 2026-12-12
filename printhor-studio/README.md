# Printhor Studio

A Progressive Web App, written in Rust and compiled to WebAssembly, to configure, build and flash
the printhor firmware. The steps, in order: pick the **board**, the **purpose** of the machine (FDM
printer, CNC, laser, robot: it picks the board profile), its **kinematics** (Cartesian, Core-XY...),
the **tools and other features**, then tune the build-time **parameters** (geometry, end-stops,
offsets, steps, speeds, timing...), get the build command and the runtime settings script, and write
the firmware image where the board takes it.

The header always shows the steps, a summary of the choices and a 3D schematic of the machine
(volume, origin, axes, end-stops, probe offset, frame and tool). It follows the configuration live,
and each part of it links to the input that sets it. Every part of the app has its own address
(`#/parameters/geometry/DEFAULT_WORLD_SIZE_FU/x`), so links and the back button work.

On a phone (told by the browser, not by the width of the window: a narrow window of a computer keeps
the desktop layout) the 3D schematic has a tab of its own. Swipe sideways anywhere on the screen, or
tap the tabs, to go between the page and the schematic; a drag on the drawing itself rotates it, and
a part of it still leads to its input, on the page.

It installs like a desktop app and works offline. Configurations, the workspace and flashing don't
need a network. Building needs the local helper (below), a small program that runs cargo on this
checkout for the app.

The plan, the decisions and the progress are tracked in `../assistant_plan.md` (hosting:
`../WEB_roadmap.md`).

## Use it online

| Channel | Address | Built from |
|---------|---------|------------|
| Stable | <https://cbruiz.github.io/printhor/studio/> | the newest release branch (`release/<version>`) |
| Beta | <https://cbruiz.github.io/printhor/studio/beta/> | the newest beta branch (`beta/<version>`) |

Both are published to GitHub Pages by `.github/workflows/studio-pages.yml` on every change of the
studio in a release or beta branch, with the same branch scheme as the prebuilt firmwares (see
[releasing.md](../releasing.md)): the newest branch of each is the highest version in its name.
`main` and the dev branches publish nothing. Nothing else is hosted: there is no server of ours and no analytics.
Configurations stay in the browser, and the firmware is built on your own computer by the local
helper (below), which the hosted app reaches at `http://127.0.0.1:7878`. The helper allows the hosted
app by default; it still needs its token.

- **Browsers**: any recent one configures, exports the build command and the settings, and
  downloads the firmware. Flashing into a folder, the board console and the RP2040 reboot need a
  Chromium browser (Chrome, Edge), which also installs it as an app.
- **The local network permission**: Chrome may ask whether the page can "access devices on your
  local network" the first time it connects to the helper. Allow it (the helper is on this
  computer). If it was denied, the app says so: re-allow it in the site settings.
- **Beta**: its own service worker, caches and saved configurations (under `beta.` keys of the
  browser storage), so trying it never touches the stable workspace. It shows a "beta" badge and
  installs as "Printhor Studio (beta)". Move configurations between them with Export / Import.
- **Versions**: the footer shows the app version, channel, git revision and build date; the header,
  the printhor version of the catalog in use (the helper's checkout when connected). An app and a
  helper with different protocols say which one to update.

## Quick start

```shell
# Once: the WebAssembly target and the Trunk bundler
rustup target add wasm32-unknown-unknown
cargo install trunk --locked

# The PWA (http://127.0.0.1:8080), rebuilt on changes
cd crates/studio-web && trunk serve --open

# A release build of the PWA in crates/studio-web/dist (static files: any HTTPS host)
cd crates/studio-web && trunk build --release
```

The catalog of boards, features and parameters (`catalog/catalog.json`) is generated from this
printhor checkout. It is bundled into the app. Regenerate it after changing printhor:

```shell
cargo run -p studio-extract              # writes catalog/catalog.json
cargo run -p studio-extract -- --check   # fails if it is stale or the sources have lint warnings
```

The flash and RAM estimates come from `catalog/footprint.json`: real builds of this checkout,
measured by `studio-footprint`. Per board, from its bare profile (a clean base, no feature): the
motion stack as one block, each feature with the block it needs and enables (`with-print-job` with
the SD card and its bus, `with-probe` with the homing and the endstops) and that block alone, the
default machine of each purpose, and the parameters that size a buffer or a queue at a second
value. The features that do not depend on the board (motion, kinematics, precision...) and the
parameters are measured on one board per target; the diagnostics are not measured. About 180
builds. The measurements carry a fingerprint of the sources: on other sources everything is
measured again (`--resume` keeps them).

Before each release, `tools/release_footprint.sh` (in the printhor checkout) regenerates the
catalog, measures everything again and checks the estimate of every `firmwares/*.conf` against its
real build (fails beyond 3 %):

```shell
tools/release_footprint.sh                                                     # all of it
cargo run --release -p studio-extract --bin studio-footprint -- --dry-run      # what it would build
cargo run --release -p studio-extract --bin studio-footprint -- --check dist/*.txt   # estimates vs builds
```

The app estimates a configuration from the measured build closest to it (adding the measured cost
of what it lacks and taking away what it has of more) and warns when the flash or the RAM gets
tight. Once the configuration is built (or a prebuilt firmware loaded), the real size is shown
beside the estimate and prevails over it: the warnings are the real build's (a prebuilt firmware
is its BIN image, with the static RAM its `.txt` tells; those published before it did leave the RAM
to the estimate). A build that failed when measured is reported as "does not build here".

Tests:

- `cargo test`: core, extract and helper (the web crate is excluded from the default members). The
  helper's tests run builds with a stand-in for cargo;
- `cargo test -p studio-web --bin studio-web route`: the route parser of the web app, natively;
- `crates/studio-web/tests/pwa-check.mjs`: the whole app in headless Chrome (wizard, routes,
  schematic links, sticky headers, dark theme, service worker, offline, phone width, writing to a
  (fake) SD card; with `HELPER_URL`/`HELPER_TOKEN`, a real build through the helper; with
  `PRINTHOR_SIM`, the board console against the native simulator). Usage in the file header;
- `crates/studio-web/tests/a11y-check.mjs`: every step against WCAG AAA (axe-core and a contrast
  check that covers the schematic), HTML5 validity (the W3C Nu checker) and the issues of Chrome's
  DevTools (a form field without id or name...). Usage in the file header.

## Layout

| Path | What |
|------|------|
| `crates/studio-core` | Model and logic shared by everything: catalog, `cfg` evaluation, feature resolution, the build specification, purpose, kinematics and precision (`machine`), the parameter panels (`layout`), flash/RAM measurements and estimates (`footprint`), validation, settings script, ELF → BIN/UF2, flashing steps |
| `crates/studio-extract` | Builds the catalog from the printhor sources (cargo features, `const_env` items, `env = "..."` vector defaults, `cfg_if!` branches) plus the curated `catalog/*.toml`. Its second binary, `studio-footprint`, measures the flash/RAM of builds (`catalog/footprint.json`) |
| `crates/studio-web` | The PWA: Leptos (client-side rendering), Trunk, the service worker (`sw.js`), the manifest, icons. `src/route.rs` (hash routes), `src/schematic.rs` (the 3D schematic, plain SVG), `src/pages/` (one page per step) |
| `crates/studio-helper` | The local build helper: a server on `127.0.0.1` (axum) that serves the catalog of the checkout and runs cargo for the app, streaming the log and returning the ELF. Protocol in `studio-core::helper` |
| `catalog/boards.toml`, `catalog/params.toml` | Curated data: MCU, memory layout, flashing methods, parameter labels and help |

## Machine geometry convention

The geometry panel edits the firmware parameters themselves (see
[the coordinate system](../doc/COORDINATE_SYSTEM.md)). The postfix of a name is its units: `_WU`
(World Units) a magnitude of the machine, not tied to any point; `_FU` (Frame Units) a coordinate
relative to the frame origin `X0 Y0 Z0` or its center. Both in mm.

| Studio | Parameter | What it is |
|--------|-----------|------------|
| Home offset | `DEFAULT_HOME_OFFSET_FU` | Where the logical origin (X0 Y0 Z0, the origin of every `_FU` value) is, from the world origin. A second x′ y′ z′ locator in the schematic, on the world origin when 0. The default `M206` (0 on every board) |
| World size | `DEFAULT_WORLD_SIZE_FU` | The operating area, drawn as a solid box from the world origin (the x y z locator); the dashed box is the whole navigable world, from the homing point to the margin after the area |
| Offset to origin | `DEFAULT_WORLD_ORIGIN_WU` | The physical distance from the point of minimum travel, the homing point (where an end-stop at the minimum is), to the world origin. Drawn as a vector from the homing point to the world origin |
| World center | `DEFAULT_WORLD_CENTER_FU` | The reference point of the kinematics. The robot kinematics (anthropomorphic) take the G-code coordinates relative to it; Cartesian and Core-XY only report it. Computed by the studio (read-only): the center of the world size box from the home offset, `world size / 2 − home offset` |
| Margin after the area | (studio only) | How far an axis may travel towards a coordinate beyond the world size: the future soft bounds, not used by the firmware yet |
| Tool to probe offset (Offsets panel) | `DEFAULT_PROBE_OFFSET_FU` | The default `M851` |
| Z probe point (Offsets panel) | `DEFAULT_Z_PROBE_POINT_FU` | Where the probe homes Z (the center of the travel by default) |
| End-stop at (End-stops and homing panel) | `X_HOME_TO_MAX`, `Y_HOME_TO_MAX` | The side of each end-stop, told by where the tool is when it triggers: Y min is the nozzle over the front edge of the bed (a moving bed at the back), Y max over the back edge (a moving bed at the front) |
| Motor direction (Stepper drivers panel) | `INVERT_X_DIR`... | Right when X+ moves the head right, Y+ the nozzle towards the back of the bed (a moving bed comes towards you), Z+ the nozzle away from the bed. A homing that runs away from its end-stop is an inverted motor, not an end-stop on the other side (that would mirror the axis) |

## Fine-grained features

A build is the feature of the board alone (its hardware: `skr_mini_e3_v3`, `nucleo64-l476rg`...,
`board_features` in `catalog/boards.toml`) plus an explicit list of fine-grained features, the
kinematics always included (`with-motion-cartessian-kinematics` too, although it is printhor's
default):

```shell
cargo build --profile release-opt --no-default-features --target thumbv6m-none-eabi --bin printhor \
  --features skr_mini_e3_v3,with-motion,with-motion-stepper,with-x-axis,with-y-axis,with-z-axis,with-e-axis,\
with-hot-end,with-hot-bed,with-fan-layer,with-motion-cartessian-kinematics,...
```

- The profiles of `printhor/Cargo.toml` (`<board>_base`, `<board>_fdm`) are presets: the studio
  expands them into their fine-grained features, on by default, and every one can be switched off
  (`removed_features` of the configuration).
- The purpose owns what it cannot do without (an FDM printer: the motion, X/Y/Z/E, the hot-end) and
  switches on its defaults (the hot-bed, the layer fan), which can be switched off. It switches off
  the features of the profile that belong to other purposes or clash with it (the arcs of a robot:
  they are incompatible with the I/J axes, a `compile_error!` of the G-code parser; switched on
  again, they are flagged and the checks refuse the build).
- Required features come by themselves, read-only: an SD card or the print jobs bring `with-spi`
  and `sd-card-uses-spi`.
- `broken_features` of `catalog/boards.toml`: features a board crate declares but that do not build
  on that board yet (the layer fan of the Nucleo-64 F410RB, which has no TIM2), flagged in the app
  and refused by the checks.
- Purposes: FDM printer, CNC mill/router, laser engraver, quadruped robot and articulated robot arm
  (incomplete: the anthropomorphic kinematics of printhor is the one of the legs).
- "↺ Start over" (header) forgets the configuration being edited and goes back to the board; the
  saved configurations and the preferences stay.

## Languages and the advanced view

- The app speaks English (the source language) and Spanish. It starts in the browser's language
  (`navigator.languages`, English when none is available) and the header has a language picker
  (remembered in this browser). The helper answers in the same language (the app sends
  `x-printhor-studio-lang`).
- Every text is written in English in the code, wrapped in `t!("…")` (or `n!("…")` for a table of
  labels, translated where shown); the translations are `crates/studio-core/i18n/<code>.json`
  (`{"English text": "translation"}`, `{name}` placeholders kept). A test fails when a marked text
  or a catalog label has no translation, when a table keeps an unused entry, or when a placeholder
  is lost. The documentation comments of the printhor sources ("Notes from the source") stay in
  English. Adding a language: a variant in `studio_core::i18n::Lang`, its JSON table, its arm in
  `i18n::table`.
- The "Advanced" switch of the header (every page, remembered) shows the low-level options: the
  diagnostics and development features, the advanced parameters, loading a firmware by hand on
  the Flash step, and the features this board and purpose rarely need (`machine::feature_is_advanced`:
  the coolant outside a CNC, the axes beyond X/Y/Z/E for FDM and X/Y/Z for CNC and laser,
  `with-motion-core` on a single-core board, `with-motion-broadcast` outside a robot,
  `step-isr-in-ram` outside an RP2040, the VREFINT/bypass switches and the logging backends). An
  enabled feature always shows, and a link to a hidden one turns the switch on.
- Every error and warning of the checks links to where it is fixed (its parameter, its feature, the
  precision picker, the features that take the flash).
- 64-bit float and 128-bit fixed point are flagged "high-performance boards only" (no board of the
  catalog has double precision in hardware), with a warning in the checks.
- On an STM32G0B1 (SKR Mini E3 V3), a firmware whose code (`.text`) goes past the first flash bank
  gets a warning in the checks (estimate) and on the Flash step (the ELF's sections, or the `Code:`
  of a prebuilt firmware's description): the prefetch fails when branching across the banks
  (erratum ES0548, section 2.2.10), so the firmware keeps it off. The constant data after the code
  does not count; an image past the bank whose code end is unknown only gets a note.

## How the PWA works

- `sw.js` precaches the app shell. The Trunk `post_build` hook (`pwa-precache.sh`) writes the file
  list and a build version into it. Only the files Trunk names after their contents come from the
  cache first; the rest (the page, the wasm-bindgen snippets, whose path does not change with their
  contents, the catalog) comes from the network when online. A build that does not start (a stale
  file of an older worker) recovers by itself: the waiting worker takes over, or the caches are
  dropped and the page reloads once (`index.html`).
- Updates wait until the user clicks "Reload to update".
- Every URL is relative, so the app works from a sub-path (GitHub Pages: `/printhor/studio/`).
  Caches are named after the scope of their worker, and the stable worker leaves `beta/` alone, so
  the beta can live inside it on the same origin.
- `STUDIO_CHANNEL=beta` at build time makes the beta (storage keys, badge, manifest name, title);
  `STUDIO_GIT_REV` and `STUDIO_BUILD_DATE`, the footer (set by the CI).
- Configurations live in `localStorage`; export them as `.printhor.json`.
- Flashing writes into a folder the user picks (SD card, `RPI-RP2` drive) with the File System
  Access API in Chromium browsers, and offers a download elsewhere. On an SD card it says what it
  found there: an unflashed image it replaced, the `.CUR` of the last update, stray images.
- The board console (end of the Flash step, Web Serial, Chromium browsers) talks to the running
  printhor: `M115` tells what runs on the board and whether it fits the configuration (firmware,
  `MACHINE_BOARD`, version); "Apply and save settings" sends the runtime settings script one
  command at a time, then `M500` and `M503`, and checks every setting against the report; a free
  G-code console with history. The picker shows printhor's USB device (`c0de:cafe`) unless "Any
  serial port" is on (UART adapters, the ST-Link virtual COM port of a Nucleo).
- RP2040 boards: "Reboot into BOOTSEL" asks a running printhor (WebUSB, its Pico SDK reset
  interface) to restart in its UF2 boot loader, so no button needs pressing.
- The "update available" banner waits while a serial session is open.

## Building the firmware

### With the local helper

The helper builds a printhor checkout: it runs from one, also for the hosted app (there is no
prebuilt helper). The first time, with [Rust](https://rustup.rs) installed:

```shell
git clone --recursive https://github.com/cbruiz/printhor
cd printhor/printhor-studio
```

Keep it up to date with `git pull` (the hosted stable app follows the newest `release/<version>`
branch, the beta the newest `beta/<version>`: `git checkout` the one matching the app in use). If the app and the helper speak different protocols, the app says which one
to update.

Start it from this directory, then paste the token it prints in "Review & build → Local helper":

```shell
cargo run --release -p studio-helper
```

It works the same on Linux, macOS and Windows, in a **sandbox** of its own: a directory where it
downloads every tool it needs, without touching your installation:

| Platform | Default sandbox |
|----------|-----------------|
| Linux, macOS | `~/.printhor-studio` |
| Windows | `%LOCALAPPDATA%\printhor-studio` |

(`$PRINTHOR_STUDIO_HOME` or `--sandbox <dir>` elsewhere). In it:

- `rustup/`, `cargo/`: rustup (from `static.rust-lang.org`, checked against its SHA-256), the
  toolchain the checkout's `rust-toolchain.toml` selects, the targets of the boards, and the crates
  cargo downloads. Your own `~/.cargo`, `~/.rustup` and `PATH` are not used;
- `tools/`: picotool (from the Raspberry Pi `pico-sdk-tools` releases, pinned SHA-256), which the
  helper runs to flash RP2040 boards over USB (below);
- `builds/<checkout>-<hash>/<board>`: one cargo target directory per board, so the next build of a
  board is incremental (a first build takes about a minute);
- `helper-token`: the token (readable by you only), so the app stays paired across restarts.

It installs nothing when it starts, only when the app asks for something that needs it: the first
build installs rustup, the toolchain and the board's target (all in the build log), the first flash
over USB downloads picotool. `--setup` installs everything ahead of time (every
target of the catalog too) and exits. `--system-toolchain` uses the tools in `PATH` instead (the
board's target must be installed then, and the builds go to `target/studio/<board>`).

**The C compiler is the one system tool.** cargo compiles and runs programs on your computer
before the firmware (build scripts, the procedural macros of Embassy, defmt and printhor), and Rust
links those with the system linker; some crates also compile C. It cannot live in the sandbox (it
comes with the C library and SDK of the system), so the helper checks it at start and before every
build, and the app explains why it is needed and how to install it when it is missing:

| Platform | Install |
|----------|---------|
| Debian, Ubuntu | `sudo apt install build-essential` (other distributions: their `gcc` package; the helper names the command) |
| macOS | `xcode-select --install` (Command Line Developer Tools) |
| Windows | Microsoft C++ Build Tools, workload "Desktop development with C++": `winget install --id Microsoft.VisualStudio.2022.BuildTools --override "--wait --passive --add Microsoft.VisualStudio.Workload.VCTools --includeRecommended"` |

**Disk space.** The app (Local helper → "Disk space of the sandbox") and `--usage` show how much the
sandbox takes and which part takes it; each part can be emptied, from the app or with
`--clean <parts>` (no helper running):

| Part | What | Emptying it |
|------|------|-------------|
| `toolchains` | rustup, the toolchains and targets, picotool | downloaded again on the next build |
| `builds` | the firmware builds of every board and checkout | the next build of each board starts from scratch |
| `sources` | the source code of the crates, downloaded by cargo | downloaded again on the next build |

```shell
cargo run --release -p studio-helper -- --usage
cargo run --release -p studio-helper -- --clean builds,sources   # or --clean all
```

**RP2040 boards over USB.** On the "Flash" step of an RP2040 board (Raspberry Pi Pico, SKR Pico),
"Flash over USB with the helper" sends the firmware to the helper, whose picotool reboots a running
printhor into BOOTSEL (the reset interface of its USB device, `c0de:cafe`), writes and verifies the
firmware and starts it: no button to press, no drive to pick (about 3 s for the SKR Pico). A board
running another firmware must be put in BOOTSEL mode by hand once. Where WebUSB is missing (Safari,
Firefox), "Reboot into BOOTSEL (helper)" does the reboot alone. With `--system-toolchain` it runs
the picotool in `PATH`. On Linux, picotool needs the udev rules of the Raspberry Pi to reach the
board without root; on Windows, a board in BOOTSEL mode needs the WinUSB driver (Zadig) once.

The log appears live in the app, and the ELF goes straight to the "Flash" step. One build runs at
a time; it can be cancelled. Once connected, the app uses the catalog of the helper's checkout, so
local changes to printhor (new features, parameters) show up without rebuilding the app.

Options: `--port N` (default 7878), `--printhor <dir>` (another checkout), `--sandbox <dir>`,
`--system-toolchain`, `--setup`, `--usage`, `--clean <parts>`, `--target-dir <dir>`,
`--allow-origin <origin>` (repeatable), `--token <t>` or `--new-token`.

Security: it listens on `127.0.0.1` only. Every request needs the token (a new one with
`--new-token`). Browser requests must come from an allowed origin: the development server
(`http://127.0.0.1:8080`, `http://localhost:8080`) and the hosted PWA (`https://cbruiz.github.io`)
by default, others with `--allow-origin`, such as the address of a fork's own GitHub Pages. The `Host` header must name the helper itself (no DNS
rebinding). Only catalog features and parameters reach cargo, with values checked against their
type, and cargo runs without a shell. Downloads are HTTPS only and checked against SHA-256 sums;
archives are unpacked inside the sandbox only.

### By hand

The "Review & build" step also gives the exact command, run from the `printhor/` directory:

```shell
DEFAULT_MAX_SPEED_PS_X=450 cargo build --profile release-opt --no-default-features \
  --features skr_mini_e3_v3,with-serial-usb,with-motion,with-motion-stepper,with-motion-cartessian-kinematics,...,with-input-shaping \
  --target thumbv6m-none-eabi --bin printhor
```

(the board alone plus the explicit list of fine-grained features, see
[Fine-grained features](#fine-grained-features)).

Then load `target/<triple>/<profile>/printhor` on the "Flash" step. The in-browser toolchain
(phase 7, experimental) may one day build without either.
