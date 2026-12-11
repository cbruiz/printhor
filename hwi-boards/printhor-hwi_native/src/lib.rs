#![allow(stable_features)]
// `async-gcode` serves the input streams of the serial ports, `thread-priority` the threads of the
// motion: without them they are not used, which cargo would report as unused dependencies
#[cfg(not(any(feature = "with-serial-usb", feature = "with-serial-port-1", feature = "with-serial-port-2")))]
use async_gcode as _;
#[cfg(not(any(feature = "with-motion", feature = "with-motion-broadcast")))]
use thread_priority as _;
mod board;
pub use board::Contract;

pub mod simulation;

/// Hooks for host-side tests of the firmware running on this simulator.
#[cfg(feature = "with-serial-port-1")]
pub mod test_hooks {
    /// Fault injection on the simulated Trinamic drivers (see `MockedTrinamicUart`)
    #[cfg(feature = "with-trinamic")]
    pub use crate::board::mocked_peripherals::{
        trinamic_clear_injections, trinamic_extruder_run_current, trinamic_inject_reset, trinamic_resets_cleared, trinamic_run_current,
        trinamic_set_fault, trinamic_set_mute,
    };
    use crate::board::mocked_peripherals::{SERIAL_PIPE, SERIAL_PORT_1_CAPTURE};
    /// Takes the simulated SD card out (`false`) or puts it back in (`true`)
    #[cfg(feature = "with-sd-card")]
    pub use crate::board::mocked_peripherals::sd_card_set_inserted;

    /// Feeds bytes to serial port 1, as if they were typed on the standard input.
    pub async fn serial_port_1_input(bytes: &[u8]) {
        SERIAL_PIPE.write_all(bytes).await;
    }

    /// Starts (or restarts) capturing what the firmware writes to serial port 1.
    pub fn serial_port_1_capture_start() {
        *SERIAL_PORT_1_CAPTURE.lock().unwrap_or_else(std::sync::PoisonError::into_inner) = Some(String::new());
    }

    /// What the firmware wrote to serial port 1 since the capture started.
    pub fn serial_port_1_captured() -> String {
        SERIAL_PORT_1_CAPTURE.lock().unwrap_or_else(std::sync::PoisonError::into_inner).clone().unwrap_or_default()
    }

    /// Stops capturing and returns what was captured.
    pub fn serial_port_1_capture_stop() -> String {
        SERIAL_PORT_1_CAPTURE.lock().unwrap_or_else(std::sync::PoisonError::into_inner).take().unwrap_or_default()
    }

    /// Makes the simulator of this process listen on a USB socket of its own,
    /// `/tmp/printhor-<pid>.sock`, so that simultaneous runs (several test runs, or a test run and
    /// an interactive simulator) never talk to each other's firmware through the shared default
    /// socket. It must be called before the board setup. Returns the path, so the caller can
    /// remove the socket file when done.
    #[cfg(feature = "with-serial-usb")]
    pub fn use_private_usb_socket() -> &'static str {
        crate::board::set_usb_socket_path(format!("/tmp/printhor-{}.sock", std::process::id()))
    }

    /// A host connected to the simulated USB serial port (the Unix socket the simulator listens on).
    #[cfg(feature = "with-serial-usb")]
    pub struct UsbHostClient {
        stream: smol::net::unix::UnixStream,
    }

    #[cfg(feature = "with-serial-usb")]
    impl UsbHostClient {
        /// Connects to the simulated USB serial port, as a host would.
        pub async fn connect() -> std::io::Result<Self> {
            Ok(Self {
                stream: smol::net::unix::UnixStream::connect(crate::board::usb_socket_path()).await?,
            })
        }

        /// Sends text to the firmware.
        pub async fn send(&mut self, text: &str) -> std::io::Result<()> {
            use smol::io::AsyncWriteExt;
            self.stream.write_all(text.as_bytes()).await
        }

        /// Reads what the firmware writes until `needle` appears (plus what follows it within
        /// 100 ms), the connection is closed or the timeout expires.
        pub async fn read_until(&mut self, needle: &str, timeout: embassy_time::Duration) -> String {
            use embassy_time::{Duration, Instant};
            use smol::io::AsyncReadExt;
            let deadline = Instant::now() + timeout;
            let mut grace_end: Option<Instant> = None;
            let mut out = String::new();
            let mut buf = [0u8; 256];
            loop {
                let limit = grace_end.map_or(deadline, |g| g.min(deadline));
                let now = Instant::now();
                if now >= limit {
                    break;
                }
                match embassy_time::with_timeout(limit - now, self.stream.read(&mut buf)).await {
                    Ok(Ok(n)) if n > 0 => {
                        out.push_str(&String::from_utf8_lossy(&buf[..n]));
                        if grace_end.is_none() && out.contains(needle) {
                            grace_end = Some(Instant::now() + Duration::from_millis(100));
                        }
                    }
                    // EOF, error or timeout
                    _ => break,
                }
            }
            out
        }

        /// Sends `line` and returns the response, until `needle` (see [Self::read_until]).
        pub async fn exchange(&mut self, line: &str, needle: &str, timeout: embassy_time::Duration) -> String {
            match self.send(line).await {
                Ok(()) => self.read_until(needle, timeout).await,
                Err(_) => String::new(),
            }
        }

        /// Closes the connection (the firmware drops it and waits for another host).
        pub fn close(self) {
            let _ = self.stream.shutdown(std::net::Shutdown::Both);
        }
    }
}

/// The build-time overrides (hwi-boards/README.md, "Build-time overrides") reach the contract
/// constants: with a variable set when this crate is built, the constant takes its value; without
/// it, the value written in the source. E.g.
/// `DEFAULT_MAX_SPEED_PS_X=250 cargo test -p printhor-hwi_native build_time_overrides`
#[cfg(all(test, feature = "with-motion", feature = "with-x-axis"))]
mod build_time_overrides_test {
    use crate::Contract;
    use printhor_hwa_common as hwa;
    use hwa::{CoordSel, HwiContract};

    /// The value the constant must have: the override (as seen by the build) or the source default
    fn expected(var: Option<&str>, default: f64) -> f64 {
        var.map(|v| v.parse::<f64>().expect("a decimal override")).unwrap_or(default)
    }

    #[test]
    fn vector_and_real_constants_take_the_build_time_overrides() {
        // Real vector (make_vector_real!): 500 in every kinematics of this board
        let max_speed_x = Contract::DEFAULT_MAX_SPEED_PS.get_coord(CoordSel::X).unwrap().to_f64();
        assert_eq!(max_speed_x, expected(option_env!("DEFAULT_MAX_SPEED_PS_X"), 500.0));
        // Real (make_real!)
        let travel_speed = Contract::DEFAULT_TRAVEL_SPEED_PS.to_f64();
        assert_eq!(travel_speed, expected(option_env!("DEFAULT_TRAVEL_SPEED_PS"), 300.0));
        // Integer vector (make_vector!): 10 micro-steps in the anthropomorphic kinematics, 8 otherwise
        let micro_steps_x = Contract::DEFAULT_MICRO_STEPS_PER_AXIS.get_coord(CoordSel::X).unwrap();
        let micro_steps_default =
            if cfg!(feature = "with-motion-anthropomorphic-kinematics") { 10.0 } else { 8.0 };
        assert_eq!(
            micro_steps_x as f64,
            expected(option_env!("DEFAULT_MICRO_STEPS_PER_AXIS_X"), micro_steps_default)
        );
        println!(
            "DEFAULT_MAX_SPEED_PS.x = {}, DEFAULT_TRAVEL_SPEED_PS = {}, DEFAULT_MICRO_STEPS_PER_AXIS.x = {}",
            max_speed_x, travel_speed, micro_steps_x
        );
    }
}

/// Every `#[const_env::env_item("NAME")]` names the constant it annotates: a constant reading the
/// variable of another one is overridden together with it. Regression of `HOT_END_THERM_BETA`
/// reading `HOT_END_THERM_NOMINAL_RESISTANCE` (Nucleo F4/L4, boilerplate, esp32: the `[env]` of the
/// checkout set the beta to 100000) and of the MKS `SERIAL_PORT2_*` reading `SERIAL_PORT1_*`.
///
/// It scans the sources of the repository checkout (all the board crates and the workspace crates),
/// so it runs on the host for the boards that cannot. Built out of the checkout (e.g. from the
/// crates.io registry) there is nothing to scan and it passes
#[cfg(test)]
mod env_item_names_test {
    use std::path::{Path, PathBuf};

    fn rust_sources(dir: &Path, out: &mut Vec<PathBuf>) {
        let Ok(entries) = std::fs::read_dir(dir) else { return };
        for entry in entries.flatten() {
            let path = entry.path();
            if path.is_dir() {
                if path.file_name().is_some_and(|n| n != "target") {
                    rust_sources(&path, out);
                }
            } else if path.extension().is_some_and(|e| e == "rs") {
                out.push(path);
            }
        }
    }

    /// `(line, variable, constant)` of every `env_item` whose variable is not the constant name
    fn mismatches(source: &str) -> Vec<(usize, String, String)> {
        const ATTR: &str = "#[const_env::env_item(\"";
        let lines: Vec<&str> = source.lines().collect();
        let mut found = Vec::new();
        for (i, line) in lines.iter().enumerate() {
            // An attribute starts its line (comments and string literals mentioning it do not)
            let Some(rest) = line.trim_start().strip_prefix(ATTR) else { continue };
            let Some(end) = rest.find('"') else { continue };
            let var = &rest[..end];
            // The annotated constant: the next `const NAME:` (attributes and docs may come between)
            let constant = lines[i + 1..].iter().take(8).find_map(|l| {
                let l = l.trim_start();
                let after = l.split_once("const ")?.1;
                let name = after.split(':').next()?.trim();
                (!name.is_empty() && name.chars().all(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || c == '_'))
                    .then(|| name.to_string())
            });
            match constant {
                Some(c) if c == var => {}
                Some(c) => found.push((i + 1, var.to_string(), c)),
                None => found.push((i + 1, var.to_string(), "<no constant>".to_string())),
            }
        }
        found
    }

    #[test]
    fn mismatches_are_detected() {
        let source = "#[const_env::env_item(\"A_B\")]\nconst A_B: u32 = 1;\n\
                      /// Doc\n#[const_env::env_item(\"X_1\")]\n#[allow(unused)]\nconst X_2: f32 = 1.0;\n";
        assert_eq!(mismatches(source), vec![(4, "X_1".to_string(), "X_2".to_string())]);
    }

    #[test]
    fn every_env_item_names_its_constant() {
        let manifest = Path::new(env!("CARGO_MANIFEST_DIR"));
        let repository = manifest.join("../..");
        if !repository.join("hwi-boards").is_dir() || !repository.join("printhor-hwa-common").is_dir() {
            return;
        }
        let mut sources = Vec::new();
        for dir in ["hwi-boards", "printhor", "printhor-hwa-common", "printhor-hwa-utils"] {
            rust_sources(&repository.join(dir), &mut sources);
        }
        assert!(!sources.is_empty());
        let mut report = Vec::new();
        for path in &sources {
            let source = std::fs::read_to_string(path).unwrap();
            for (line, var, constant) in mismatches(&source) {
                report.push(format!("{}:{}: env_item(\"{}\") on {}", path.display(), line, var, constant));
            }
        }
        assert!(report.is_empty(), "env_item names differing from their constant:\n{}", report.join("\n"));
    }
}

#[cfg(not(feature = "s-plot-bin"))]
#[cfg(test)]
mod integration_test {
    use printhor_hwa_common as hwa;
    use hwa::HwiContract;
    use std::marker::PhantomData;
    use std::sync::{Condvar, Mutex};
    use printhor_hwa_common::CoordSel;
    use printhor_hwa_common::traits::StepActuatorTrait;
    use crate::Contract;

    pub static TEST_SIGNAL: hwa::PersistentState<hwa::SyncCsMutexType, bool> =
        hwa::PersistentState::new();

    struct Signaler {
        mutex: Mutex<bool>,
        condvar: Condvar,
    }

    impl Signaler {
        fn new() -> Self {
            Self {
                mutex: Mutex::new(false),
                condvar: Condvar::new(),
            }
        }

        fn wait(&self) {
            let mut signaled = self.mutex.lock().unwrap();
            while !*signaled {
                signaled = self.condvar.wait(signaled).unwrap();
            }
            *signaled = false;
        }
    }

    pub struct MockedExecutor {
        inner: embassy_executor::raw::Executor,
        not_send: PhantomData<*mut ()>,
        signaler: &'static Signaler,
    }

    impl MockedExecutor {
        /// Create a new Executor.
        pub fn new() -> Self {
            let signaler = Box::leak(Box::new(Signaler::new()));
            Self {
                inner: embassy_executor::raw::Executor::new(signaler as *mut Signaler as *mut ()),
                not_send: PhantomData,
                signaler,
            }
        }

        pub fn run(&'static mut self, init: impl FnOnce(embassy_executor::Spawner)) {
            init(self.inner.spawner());

            loop {
                unsafe { self.inner.poll() };
                if TEST_SIGNAL.signaled() {
                    break;
                }
                self.signaler.wait()
            }
        }
    }

    async fn do_machine_test(spawner: embassy_executor::Spawner) {
        Contract::init_logger();
        let mut context = crate::Contract::init(spawner).await;

        context.motion_pins.set_enabled(CoordSel::all_axis(), true);
        context.motion_pins.step_high(CoordSel::all_axis());

        #[cfg(feature = "with-e-axis")]
        assert!(context.motion_pins.e_step_pin.is_high());
        #[cfg(feature = "with-x-axis")]
        assert!(context.motion_pins.x_step_pin.is_high());
        #[cfg(feature = "with-y-axis")]
        assert!(context.motion_pins.y_step_pin.is_high());
        #[cfg(feature = "with-z-axis")]
        assert!(context.motion_pins.z_step_pin.is_high());

        context.motion_pins.step_low(CoordSel::all_axis());

        #[cfg(feature = "with-e-axis")]
        assert!(context.motion_pins.e_step_pin.is_low());
        #[cfg(feature = "with-x-axis")]
        assert!(context.motion_pins.x_step_pin.is_low());
        #[cfg(feature = "with-y-axis")]
        assert!(context.motion_pins.y_step_pin.is_low());
        #[cfg(feature = "with-z-axis")]
        assert!(context.motion_pins.z_step_pin.is_low());

        context.motion_pins.step_high(CoordSel::all_axis());

        #[cfg(feature = "with-e-axis")]
        assert!(context.motion_pins.e_step_pin.is_high());
        #[cfg(feature = "with-x-axis")]
        assert!(context.motion_pins.x_step_pin.is_high());
        #[cfg(feature = "with-y-axis")]
        assert!(context.motion_pins.y_step_pin.is_high());
        #[cfg(feature = "with-z-axis")]
        assert!(context.motion_pins.z_step_pin.is_high());
        
        TEST_SIGNAL.signal(true);
    }

    #[test]
    fn machine_test() {
        std::env::set_current_dir(std::env::current_dir().unwrap().parent().unwrap()).unwrap();
        // 1. Init embassy runtime
        let executor = hwa::make_static_ref!("Executor", MockedExecutor, MockedExecutor::new());

        /// The test entry-point
        #[embassy_executor::task(pool_size = 1)]
        async fn mocked_main(spawner: embassy_executor::Spawner) {
            do_machine_test(spawner).await;
            if TEST_SIGNAL.wait().await {
                hwa::info!("Integration task Succeeded");
            } else {
                panic!("Integration task Failed");
            }
        }

        // 2. Spawn the [mocked_main] task
        executor.run(|spawner| {
            let _tk = spawner.spawn(mocked_main(spawner).unwrap());
        });
        hwa::info!("executor gone...");
    }

    #[cfg(test)]
    mod test {
        use printhor_hwa_common as hwa;
        use crate::board::mocked_peripherals;
        use mocked_peripherals::{MockedIOPin, PinState};

        #[test]
        fn test_internals() {
            let _pin_state = hwa::make_static_ref!(
            "GlobalPinState",
            mocked_peripherals::PinsCell<PinState>,
            mocked_peripherals::PinsCell::new(PinState::new())
        );
            let mut pin = MockedIOPin::new(0, _pin_state);
            // Test it does not fail when _pin_state is locked
            pin.set_high();
            assert_eq!(pin.is_high(), true);
            assert_eq!(pin.is_low(), false);
            pin.set_low();
            assert_eq!(pin.is_high(), false);
            assert_eq!(pin.is_low(), true);
            pin.toggle();
            assert_eq!(pin.is_high(), true);
            assert_eq!(pin.is_low(), false);
            pin.toggle();
            assert_eq!(pin.is_high(), false);
            assert_eq!(pin.is_low(), true);
        }
    }
}
