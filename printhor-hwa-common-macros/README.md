[![crates.io](https://img.shields.io/crates/v/printhor-hwa-common-macros.svg)](https://crates.io/crates/printhor-hwa-common-macros)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)

# printhor-hwa-common-macros

The procedural macros of the [Printhor](https://github.com/cbruiz/printhor) hardware abstraction
layer. They are re-exported by [printhor-hwa-common](https://crates.io/crates/printhor-hwa-common),
which is the crate to depend on.

- `make_static_ref!`, `make_static_sync_controller!`, `make_static_async_controller!`: a
  `'static` instance (a peripheral, a controller behind a mutex) without heap, as the boards set
  up their hardware.
- `make_vector!`, `make_vector_real!`: a per-axis vector constant (`x = 80, y = 80, z = 400`),
  each axis overridable at build time by an environment variable (`NAME_X`, `NAME_E`...).
- `make_real!`, `make_optional_real!`: a constant of the configured numeric precision (`Real`:
  f32, f64, 64-bit or 128-bit fixed point), optionally overridable at build time
  (`env = "NAME"`).
- `no_log!`: discards a log line when no log feature is enabled.

The build-time overrides are described in `hwi-boards/README.md` ("Build-time overrides") of the
repository.

## License

MIT
