//! The catalog: what a printhor checkout offers to configure.
//!
//! It is produced by `studio-extract` from the printhor sources (cargo features, build-time
//! parameters and their defaults) merged with the curated board metadata of `catalog/boards.toml`
//! (MCU, memory layout, flashing methods), and consumed by the web front-end and the local helper.

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

use crate::cfg::{CfgEnv, CfgExpr};
use crate::features::ResolvedFeatures;

/// Version of the catalog format. Bumped on incompatible changes
/// The version of the catalog format and of the logic reading it. 2: per board, the glossary, the
/// bus of the SD card (`with-sdio`), the incompatibilities and the defaults it skips. A helper built
/// before it resolves the configurations as then (an SD card always on SPI): the app does not take
/// its catalog
pub const CATALOG_SCHEMA: u32 = 2;

/// The name of the firmware crate (its features are the user-facing ones)
pub const FIRMWARE_CRATE: &str = "printhor";

/// The axes of printhor, in the order of `TVector` (see `printhor-hwa-common`)
pub const AXES: [&str; 13] = ["e", "x", "y", "z", "a", "b", "c", "i", "j", "k", "u", "v", "w"];

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Catalog {
    pub schema: u32,
    pub source: SourceInfo,
    pub boards: Vec<Board>,
    /// The features of the firmware crate, in declaration order
    pub features: Vec<Feature>,
    /// The feature tables of the crates taking part in the feature resolution (the firmware and
    /// the board crates), by crate name
    pub crates: BTreeMap<String, CrateFeatures>,
    /// Build-time parameters (environment variables read at compile time)
    pub params: Vec<Param>,
    /// Problems found while extracting (lints, drift between the curated data and the sources)
    #[serde(default)]
    pub warnings: Vec<String>,
    /// The MCU resources (pins, timers, DMA channels, peripherals) each board uses, and the features
    /// that use them: the glossary of the studio. Fixed by the board code, not configurable yet
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub peripherals: Vec<PeripheralUse>,
}

/// The bus of the SD card of a board
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum SdCardBus {
    /// On an SPI bus (most boards): `with-spi` and `sd-card-uses-spi`
    #[default]
    Spi,
    /// On the SDIO of the MCU (MKS Robin Nano V1.2): `with-sdio` and `sd-card-uses-sdio`
    Sdio,
}

impl SdCardBus {
    pub fn is_spi(&self) -> bool {
        *self == SdCardBus::Spi
    }

    /// The features `with-sd-card` requires on a board with this bus
    pub fn features(&self) -> &'static [&'static str] {
        match self {
            SdCardBus::Spi => &["with-spi", "sd-card-uses-spi"],
            SdCardBus::Sdio => &["with-sdio", "sd-card-uses-sdio"],
        }
    }

    /// The bus feature itself (`with-spi`, `with-sdio`): hidden on the boards of the other bus
    pub fn bus(&self) -> &'static str {
        match self {
            SdCardBus::Spi => "with-spi",
            SdCardBus::Sdio => "with-sdio",
        }
    }

    /// The feature selecting the bus (set by the studio, never by hand)
    pub fn bus_feature(&self) -> &'static str {
        match self {
            SdCardBus::Spi => "sd-card-uses-spi",
            SdCardBus::Sdio => "sd-card-uses-sdio",
        }
    }
}

fn one_extruder() -> u32 {
    1
}

/// The timers of the hardware step engine of a board (`step-engine-dma`): they split a tick of
/// the step clock (`STEP_PLANNER_CLOCK_FREQUENCY`) into a whole number of counts, each a whole
/// number of timer clocks, or the firmware does not build
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub struct StepEngineClock {
    /// The clock of its timers, Hz
    pub timer_hz: u64,
    /// The counts of a tick (its time unit: 64 on the SKR Mini E3, 2⁻⁶ of a tick). 1 when not given
    #[serde(default = "one_count", skip_serializing_if = "is_one_count")]
    pub counts_per_tick: u64,
}

fn one_count() -> u64 {
    1
}

fn is_one_count(n: &u64) -> bool {
    *n == 1
}

impl StepEngineClock {
    /// The rate of a count at the slowest tick, Hz: the step clocks the engine takes are its
    /// divisors
    pub fn base_hz(&self) -> u64 {
        self.timer_hz / self.counts_per_tick.max(1)
    }

    /// Whether the engine takes a step clock (Hz)
    pub fn takes(&self, clock: u64) -> bool {
        clock > 0 && self.timer_hz.is_multiple_of(self.counts_per_tick.max(1)) && self.base_hz().is_multiple_of(clock)
    }

    /// The step clocks the engine takes nearest to `clock` (Hz): the one below and the one above
    pub fn nearest(&self, clock: f64) -> (Option<u64>, Option<u64>) {
        let base = self.base_hz();
        if base == 0 || !clock.is_finite() || clock <= 0.0 {
            return (None, None);
        }
        // The divisors of the base around the clock: base / k, for k around base / clock
        let k = (base as f64 / clock).floor().max(1.0) as u64;
        let below = (k.max(1)..=base).find(|k| base.is_multiple_of(*k) && (base / k) as f64 <= clock).map(|k| base / k);
        let above = (1..=k.min(base)).rev().find(|k| base.is_multiple_of(*k) && (base / k) as f64 >= clock).map(|k| base / k);
        (below, above)
    }
}

fn is_one_extruder(n: &u32) -> bool {
    *n == 1
}

/// Two features that exclude each other on a board
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct BoardConflict {
    pub features: [String; 2],
    /// Why (English, translated)
    pub reason: String,
}

/// A default of some purposes a board goes without
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct SkipDefault {
    pub feature: String,
    /// The purposes (ids) it is skipped for; none: every one
    #[serde(default)]
    pub purposes: Vec<String>,
    /// Why (English, translated)
    pub reason: String,
}

impl Board {
    /// The feature a board says excludes `feature`, with the reason
    pub fn conflict_of(&self, feature: &str) -> impl Iterator<Item = (&str, &str)> {
        self.conflicts.iter().filter_map(move |c| {
            if c.features[0] == feature {
                Some((c.features[1].as_str(), c.reason.as_str()))
            } else if c.features[1] == feature {
                Some((c.features[0].as_str(), c.reason.as_str()))
            } else {
                None
            }
        })
    }
}

/// An MCU resource a board uses (`PA15`, `TIM2`, `DMA1_CH1`, `USART2`, `PIN_24`, `PWM_SLICE4`...)
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct PeripheralUse {
    pub board: String,
    pub resource: String,
    /// The features using it (none: the board always does)
    pub features: Vec<String>,
    /// What the board code makes of it: the bindings or fields it ends in (`probe_pwm`, `ps_on`,
    /// `x_step_pin`...)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub roles: Vec<String>,
    /// The signal it carries: the parameters of the constructors it is passed to, outer first and
    /// `/` separated (`rx`, `tx_dma`, `ch1/pwm_out`, `x_stepper_pin/io`), see [signal_text]
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub signals: Vec<String>,
    /// The internal resistor of an input pin, as the board code configures it (`Pull::Up` of
    /// `Input::new(pin, Pull::Up)`): `up`, `down` or `none`. `None`: not an input, or not told
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pull: Option<String>,
    /// The level an output pin starts at, as the board code configures it (`Level::Low` of
    /// `Output::new(pin, Level::Low, speed)`): `low` or `high`. `None`: not an output, or not told
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub level: Option<String>,
}

/// What an MCU resource is
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum ResourceKind {
    Pin,
    Timer,
    Dma,
    Peripheral,
}

impl ResourceKind {
    /// The kind of a resource name: `PA15`/`PIN_24` a pin, `TIM2`/`PWM_SLICE4` a timer (PWM),
    /// `DMA1_CH1`/`DMA_CH0` a DMA channel, the rest a peripheral (serial ports, buses, ADC, USB...)
    pub fn of(resource: &str) -> ResourceKind {
        let stm32_pin = resource.len() >= 3
            && resource.starts_with('P')
            && resource.as_bytes()[1].is_ascii_uppercase()
            && resource[2..].chars().all(|c| c.is_ascii_digit());
        if stm32_pin || resource.starts_with("PIN_") {
            ResourceKind::Pin
        } else if resource.starts_with("TIM") || resource.starts_with("PWM_SLICE") {
            ResourceKind::Timer
        } else if resource.starts_with("DMA") {
            ResourceKind::Dma
        } else {
            ResourceKind::Peripheral
        }
    }

    pub fn label(&self) -> String {
        match self {
            ResourceKind::Pin => crate::t!("Pins"),
            ResourceKind::Timer => crate::t!("Timers (PWM)"),
            ResourceKind::Dma => crate::t!("DMA channels"),
            ResourceKind::Peripheral => crate::t!("Peripherals"),
        }
    }

    /// What it is, for the glossary
    pub fn description(&self) -> String {
        match self {
            ResourceKind::Pin => crate::t!("A pin of the microcontroller, wired to a connector of the board (a signal: step, direction, a sensor, a heater...)."),
            ResourceKind::Timer => crate::t!("A hardware timer: it generates the PWM signals (heaters, fans, laser or spindle, servo of the probe) without the CPU."),
            ResourceKind::Dma => crate::t!("A DMA channel: it moves the data of a peripheral (a serial port, SPI, I2C, the ADC) to memory without the CPU."),
            ResourceKind::Peripheral => crate::t!("A peripheral of the microcontroller: serial ports (USART/UART), buses (SPI, I2C), the analog to digital converter (ADC), USB, the second core..."),
        }
    }
}

impl Catalog {
    /// The resources a board uses, by kind then name
    pub fn peripherals_of(&self, board: &str) -> Vec<&PeripheralUse> {
        let mut out: Vec<&PeripheralUse> = self.peripherals.iter().filter(|p| p.board == board).collect();
        out.sort_by(|a, b| (ResourceKind::of(&a.resource), natural(&a.resource)).cmp(&(ResourceKind::of(&b.resource), natural(&b.resource))));
        out
    }

    /// What a resource of a board does: the curated label, else the bindings of the board code made
    /// readable (`x_step_pin` → "X step pin"), translated. Empty when the code does not tell
    pub fn resource_function(&self, board: &str, usage: &PeripheralUse) -> String {
        if let Some(label) = self.board(board).and_then(|b| b.resource_labels.get(&usage.resource)) {
            return crate::i18n::tr(label);
        }
        let mut roles: Vec<String> = usage.roles.iter().map(|r| crate::i18n::tr(&role_text(r))).collect();
        roles.dedup();
        let mut signals: Vec<String> = usage
            .signals
            .iter()
            .map(|path| path.split('/').map(signal_text).collect::<Vec<_>>().join(" \u{b7} "))
            .collect();
        signals.dedup();
        match (roles.join(", "), signals.join(", ")) {
            (roles, signals) if signals.is_empty() => roles,
            (roles, signals) if roles.is_empty() => upper_first(&signals),
            (roles, signals) => format!("{roles}: {signals}"),
        }
    }

    /// Whether a feature uses a resource of a board (it links to the glossary)
    pub fn feature_uses_peripherals(&self, board: &str, feature: &str) -> bool {
        self.peripherals.iter().any(|p| p.board == board && p.features.iter().any(|f| f == feature))
    }
}

/// The signals [signal_text] has a text for
const KNOWN_SIGNALS: [&str; 27] = [
    "rx", "tx", "sck", "clk", "mosi", "miso", "cs", "scl", "sda", "dp", "dm", "tx_dma", "rx_dma", "dma", "ch1", "ch2", "ch3", "ch4", "pwm_out",
    "pwm_a", "pwm_b", "output", "input", "input_exti", "exti", "io", "analog",
];

/// What a signal is (a parameter of the constructor a resource is passed to, see
/// [PeripheralUse::signals]), translated: `rx` → "RX (receive)", `mosi` → "MOSI (data out)"...
pub fn signal_text(signal: &str) -> String {
    match signal {
        "rx" => crate::t!("RX (receive)"),
        "tx" => crate::t!("TX (transmit)"),
        "sck" | "clk" => crate::t!("SCK (clock)"),
        "mosi" => crate::t!("MOSI (data out)"),
        "miso" => crate::t!("MISO (data in)"),
        "cs" => crate::t!("CS (chip select)"),
        "scl" => crate::t!("SCL (clock)"),
        "sda" => crate::t!("SDA (data)"),
        "dp" => crate::t!("USB D+"),
        "dm" => crate::t!("USB D\u{2212}"),
        "tx_dma" => crate::t!("DMA of the transmission"),
        "rx_dma" => crate::t!("DMA of the reception"),
        "dma" => crate::t!("DMA"),
        "ch1" => crate::t!("channel 1"),
        "ch2" => crate::t!("channel 2"),
        "ch3" => crate::t!("channel 3"),
        "ch4" => crate::t!("channel 4"),
        "pwm_out" => crate::t!("PWM output"),
        "pwm_a" => crate::t!("PWM output A"),
        "pwm_b" => crate::t!("PWM output B"),
        "output" => crate::t!("digital output"),
        "input" => crate::t!("digital input"),
        "input_exti" => crate::t!("digital input (interrupt)"),
        "exti" => crate::t!("interrupt line"),
        "io" => crate::t!("digital input/output"),
        "analog" => crate::t!("analog input"),
        other => crate::i18n::tr(&role_text(other)),
    }
}

fn upper_first(text: &str) -> String {
    let mut chars = text.chars();
    match chars.next() {
        Some(first) => first.to_uppercase().collect::<String>() + chars.as_str(),
        None => String::new(),
    }
}

/// A binding of the board code as text: `x_step_pin` → "X step pin", `hotend_hotbed_adc` → "Hot end
/// and hot bed ADC"
pub fn role_text(role: &str) -> String {
    let words: Vec<String> = role
        .trim_matches('_')
        .split('_')
        .filter(|w| !w.is_empty())
        .map(|w| match w {
            "hotend" => "hot end".to_string(),
            "hotbed" => "hot bed".to_string(),
            "endstop" => "end-stop".to_string(),
            "pwm" | "adc" | "uart" | "spi" | "i2c" | "usb" | "tim3" | "sd" => w.to_uppercase(),
            "dir" => "direction".to_string(),
            "drv" => "driver".to_string(),
            "extra1" => "extra 1".to_string(),
            w if w.starts_with("spi") || w.starts_with("tim") => w.to_uppercase(),
            "ps" => "PS".to_string(),
            "on" => "ON".to_string(),
            w if w.len() == 1 => w.to_uppercase(),
            w => w.to_string(),
        })
        .collect();
    let mut text = words.join(" ").replace("hot end hot bed", "hot end and hot bed").replace("PS ON", "PS-ON");
    if let Some(first) = text.get(0..1) {
        text = first.to_uppercase() + &text[1..];
    }
    text
}

/// A sort key that orders `PA2` before `PA10`
fn natural(text: &str) -> (String, u32) {
    let digits: String = text.chars().rev().take_while(|c| c.is_ascii_digit()).collect::<Vec<_>>().into_iter().rev().collect();
    (text[..text.len() - digits.len()].to_string(), digits.parse().unwrap_or(0))
}

#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct SourceInfo {
    /// Version of the firmware crate
    pub version: String,
    /// Git revision of the checkout, when known
    pub git_rev: Option<String>,
    /// Whether the checkout had uncommitted changes
    pub dirty: bool,
}

/// Feature maturity, as the printhor convention: TODO → Draft → Incubation → Testing →
/// Functional → Done
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq, PartialOrd, Ord, Default)]
#[serde(rename_all = "snake_case")]
pub enum Maturity {
    Todo,
    #[default]
    Draft,
    Incubation,
    Testing,
    Functional,
    AlmostFunctional,
    Done,
}

impl Maturity {
    pub fn label(&self) -> String {
        match self {
            Maturity::Todo => crate::t!("TODO"),
            Maturity::Draft => crate::t!("Draft"),
            Maturity::Incubation => crate::t!("Incubation"),
            Maturity::Testing => crate::t!("Testing"),
            Maturity::Functional => crate::t!("Functional"),
            Maturity::AlmostFunctional => crate::t!("Almost functional"),
            Maturity::Done => crate::t!("Done"),
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Board {
    /// Stable identifier (e.g. `skr_mini_e3_v3`)
    pub id: String,
    pub label: String,
    pub vendor: String,
    pub mcu: String,
    /// CPU core description (e.g. `Cortex-M0+ @ 64 MHz, no FPU`)
    pub core: String,
    /// Rust target triple
    pub target: String,
    pub status: Maturity,
    /// The board crate (e.g. `printhor-hwi_skr_mini_e3`)
    pub crate_name: String,
    /// The firmware features of the board alone (its hardware). A build is these plus an explicit
    /// list of fine-grained features. Empty (older catalogs): the profiles select the board
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub board_features: Vec<String>,
    /// The source file of the board code that takes its resources (pins, timers...), relative to
    /// the checkout: the glossary is extracted from it
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub board_source: Option<String>,
    /// What a resource does, where the board code alone does not tell (pins sharing one timer
    /// binding): resource → label (English, translated)
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub resource_labels: BTreeMap<String, String>,
    /// Pairs of features that exclude each other on this board (they share a pin or a timer: the
    /// probe and the laser on the BLTouch header of the MKS), with the reason
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub conflicts: Vec<BoardConflict>,
    /// Defaults of a purpose this board goes without (they do not fit its flash), with the reason
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub skip_defaults: Vec<SkipDefault>,
    /// The bus of the SD card of the board: what `with-sd-card` requires
    #[serde(default, skip_serializing_if = "SdCardBus::is_spi")]
    pub sd_card_bus: SdCardBus,
    /// Features the board crate declares that do not build on this board yet, with the reason
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub broken_features: BTreeMap<String, String>,
    /// The extruders the board drives (`NUM_EXTRUDERS` at most, its `MAX_EXTRUDERS`): 1 when not
    /// given
    #[serde(default = "one_extruder", skip_serializing_if = "is_one_extruder")]
    pub max_extruders: u32,
    /// Features whose outputs the extra extruders take (more than one extruder excludes them),
    /// with the reason
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub extruder_conflicts: BTreeMap<String, String>,
    /// The machine profiles: presets of firmware features (expanded into fine-grained ones when
    /// the board has [Board::board_features])
    pub profiles: Vec<Profile>,
    pub memory: Memory,
    /// Flashing methods, the preferred one first
    pub flash: Vec<FlashMethod>,
    /// The value of `--cfg board="..."` (selects the runner of `.cargo/config.toml`)
    #[serde(default)]
    pub cfg_board: Option<String>,
    /// The USB device of the running firmware (printhor's own USB serial), when the board has one
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub usb: Option<UsbDevice>,
    /// What a running printhor reports as `MACHINE_BOARD` (`M115`): tells the board on the other end
    /// of the serial console
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub machine_board: Option<String>,
    /// The timers of its hardware step engine (`step-engine-dma`), when it has one
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step_engine: Option<StepEngineClock>,
    #[serde(default)]
    pub notes: Vec<String>,
}

/// The USB device printhor presents (a CDC serial port; on the RP2040 also the Pico SDK reset
/// interface, which reboots the board in its BOOTSEL mode)
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub struct UsbDevice {
    pub vendor_id: u16,
    pub product_id: u16,
    /// The vendor interface (class 0xff, subclass 0, protocol 1) answering the reset requests
    #[serde(default)]
    pub reset_interface: bool,
}

impl Board {
    pub fn profile(&self, id: &str) -> Option<&Profile> {
        self.profiles.iter().find(|p| p.id == id)
    }

    /// More than one core (`Dual Cortex-M0+`): the motion can run on a core of its own
    pub fn is_multicore(&self) -> bool {
        let core = self.core.to_ascii_lowercase();
        ["dual", "quad", "multi"].iter().any(|w| core.starts_with(w) || core.contains(&format!(" {w}")))
    }

    /// A Raspberry Pi microcontroller (RP2040)
    pub fn is_raspberry_pi(&self) -> bool {
        self.mcu.to_ascii_uppercase().starts_with("RP2")
    }

    /// Double precision in hardware, or a host computer (the native simulator): 64-bit float and
    /// 128-bit fixed point only make sense there. No microcontroller of the catalog has it
    pub fn is_high_performance(&self) -> bool {
        !(self.target.starts_with("thumb") || self.target.starts_with("riscv32") || self.target.starts_with("xtensa"))
            || self.core.to_ascii_lowercase().contains("double-precision")
    }

    /// The `cfg` environment of a build of this board (only `target_arch` and `target_os`, which is
    /// what the board sources test besides features)
    pub fn cfg_env<'a>(&self, features: &'a ResolvedFeatures, krate: &str) -> CfgEnv<'a> {
        let (arch, os) = if self.target.starts_with("thumb") {
            ("arm", "none")
        } else if self.target.starts_with("xtensa") {
            ("xtensa", "none")
        } else if self.target.starts_with("riscv") {
            ("riscv32", "none")
        } else {
            ("", "")
        };
        CfgEnv {
            features: features.of(krate),
            target_arch: arch.to_string(),
            target_os: os.to_string(),
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Profile {
    /// Stable identifier, unique in the catalog (e.g. `skr_pico_v1_fdm`, `nucleo64-l476rg`)
    pub id: String,
    /// Features of the firmware crate selecting it, all required: e.g. `["skr_pico_v1_fdm"]`,
    /// or the board family plus the chip: `["nucleo_64_arduino_cnc_hat", "nucleo64-l476rg"]`
    pub features: Vec<String>,
    pub label: String,
    #[serde(default)]
    pub description: String,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub struct Memory {
    /// Start of the flash memory
    pub flash_base: u32,
    /// Size of the flash memory, in bytes
    pub flash_size: u32,
    /// Offset of the firmware image from `flash_base` (the bootloader size, 0 if none)
    pub app_offset: u32,
    /// Size of the RAM, in bytes
    pub ram_size: u32,
}

impl Memory {
    pub fn app_base(&self) -> u32 {
        self.flash_base + self.app_offset
    }

    /// Room left for the firmware image
    pub fn app_capacity(&self) -> u32 {
        self.flash_size - self.app_offset
    }
}

/// One of the image names a bootloader may look for on the SD card
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub struct SdImageVariant {
    pub file_name: String,
    /// Which variant of the board takes it (translatable)
    pub label: String,
    /// Renamed to this once flashed (informative)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub renamed_to: Option<String>,
}

/// The SD card image of a method: its file name and the name it gets once flashed
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SdImage {
    pub file_name: String,
    pub renamed_to: Option<String>,
    pub encryption: Option<SdEncryption>,
}

impl FlashMethod {
    /// The image an SD card method writes, given the variant the user chose (`None`, or one the
    /// method does not have: the default)
    pub fn sd_image(&self, chosen: Option<&str>) -> Option<SdImage> {
        let FlashMethod::SdCard { file_name, renamed_to, encryption, variants } = self else { return None };
        Some(match variants.iter().find(|v| Some(v.file_name.as_str()) == chosen) {
            Some(v) => SdImage { file_name: v.file_name.clone(), renamed_to: v.renamed_to.clone(), encryption: *encryption },
            None => SdImage { file_name: file_name.clone(), renamed_to: renamed_to.clone(), encryption: *encryption },
        })
    }
}

/// How a bootloader wants the image on the SD card
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum SdEncryption {
    /// The MKS Robin Nano V1.x bootloaders (STM32F103): XOR with a 32-byte key over bytes
    /// 320..31040, as Marlin's `encrypt_mks` (see [crate::flash::mks_encrypt])
    Mks,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum FlashMethod {
    /// The board bootloader flashes a binary image found on the SD card at boot
    SdCard {
        /// File name expected by the bootloader
        file_name: String,
        /// Renamed to this once flashed (informative)
        #[serde(default)]
        renamed_to: Option<String>,
        /// The bootloader takes the image encrypted (the MKS Robin Nano V1.x)
        #[serde(default, skip_serializing_if = "Option::is_none")]
        encryption: Option<SdEncryption>,
        /// The names the bootloader may look for, when it depends on the board variant (the MKS
        /// Robin Nano: `Robin_nano35.bin` or `Robin_nano43.bin`, by the display). The user picks
        /// one ([crate::BuildSpec::sd_image]); `file_name` is the default
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        variants: Vec<SdImageVariant>,
    },
    /// A USB mass storage device (ST-Link of a Nucleo, RP2040 BOOTSEL) taking a dropped image
    MassStorage {
        /// Volume label to look for (e.g. `RPI-RP2`, `NODE_L476RG`)
        volume: String,
        format: ImageFormat,
    },
    /// A debug probe (probe-rs, ST-Link, ...): not available from the browser, documented only
    Probe {
        chip: String,
        /// Command line to run on a computer with probe-rs
        command: String,
    },
    /// Espressif serial bootloader (esptool over Web Serial)
    Esptool { chip: String },
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ImageFormat {
    /// Raw binary from the application base address
    Bin,
    /// UF2 blocks with the given family ID
    Uf2 { family_id: u32 },
}

/// The UF2 family of the RP2040
pub const UF2_FAMILY_RP2040: u32 = 0xe48b_ff56;

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[serde(rename_all = "snake_case")]
pub enum FeatureGroup {
    Board,
    Machine,
    Axes,
    Kinematics,
    Motion,
    Thermal,
    Tools,
    Peripherals,
    Communication,
    Storage,
    Precision,
    Compatibility,
    Diagnostics,
    /// Development-only features (tests, plotting binaries): hidden by default
    Development,
}

impl FeatureGroup {
    pub fn label(&self) -> String {
        match self {
            FeatureGroup::Board => crate::t!("Board profiles"),
            FeatureGroup::Machine => crate::t!("Machine profiles"),
            FeatureGroup::Axes => crate::t!("Axes"),
            FeatureGroup::Kinematics => crate::t!("Kinematics"),
            FeatureGroup::Motion => crate::t!("Motion and Planning"),
            FeatureGroup::Thermal => crate::t!("Heaters"),
            FeatureGroup::Tools => crate::t!("Tools and fans"),
            FeatureGroup::Peripherals => crate::t!("Peripherals"),
            FeatureGroup::Communication => crate::t!("Communication"),
            FeatureGroup::Storage => crate::t!("Storage"),
            FeatureGroup::Precision => crate::t!("Numeric precision"),
            FeatureGroup::Compatibility => crate::t!("Host compatibility"),
            FeatureGroup::Diagnostics => crate::t!("Diagnostics and metrics"),
            FeatureGroup::Development => crate::t!("Development"),
        }
    }

    pub const ALL: [FeatureGroup; 14] = [
        FeatureGroup::Board,
        FeatureGroup::Machine,
        FeatureGroup::Axes,
        FeatureGroup::Kinematics,
        FeatureGroup::Motion,
        FeatureGroup::Thermal,
        FeatureGroup::Tools,
        FeatureGroup::Peripherals,
        FeatureGroup::Communication,
        FeatureGroup::Storage,
        FeatureGroup::Precision,
        FeatureGroup::Compatibility,
        FeatureGroup::Diagnostics,
        FeatureGroup::Development,
    ];
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Feature {
    pub name: String,
    /// The comment above the feature in `Cargo.toml`
    #[serde(default)]
    pub description: String,
    pub group: FeatureGroup,
    /// Mutually exclusive with these features (e.g. the numeric precisions)
    #[serde(default)]
    pub conflicts: Vec<String>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct CrateFeatures {
    /// `[features]` table
    pub features: BTreeMap<String, Vec<String>>,
    /// Optional dependencies (implicit features unless referenced with `dep:`)
    #[serde(default)]
    pub optional_deps: Vec<String>,
    /// The entries of a feature marked as a recommended default (`"with-arcs", # default` in
    /// `Cargo.toml`): on by default, but optional. The other entries are mandatory
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub defaults: BTreeMap<String, Vec<String>>,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[serde(rename_all = "snake_case")]
pub enum ParamGroup {
    /// Step clock, sampling (micro-segment) frequency, queue sizes
    MotionTiming,
    /// World size, center, homing point, probe offset
    Geometry,
    /// Speeds, accelerations, jerks, steps per unit
    Dynamics,
    Homing,
    Thermal,
    Drivers,
    Communication,
    System,
    Units,
}

impl ParamGroup {
    pub fn label(&self) -> String {
        match self {
            ParamGroup::MotionTiming => crate::t!("Motion timing (sampling)"),
            ParamGroup::Geometry => crate::t!("Geometry and offsets"),
            ParamGroup::Dynamics => crate::t!("Dynamics and steps"),
            ParamGroup::Homing => crate::t!("Homing and probing"),
            ParamGroup::Thermal => crate::t!("Heaters and thermistors"),
            ParamGroup::Drivers => crate::t!("Stepper drivers"),
            ParamGroup::Communication => crate::t!("Communication"),
            ParamGroup::System => crate::t!("System"),
            ParamGroup::Units => crate::t!("Units"),
        }
    }

    pub const ALL: [ParamGroup; 9] = [
        ParamGroup::MotionTiming,
        ParamGroup::Geometry,
        ParamGroup::Dynamics,
        ParamGroup::Homing,
        ParamGroup::Thermal,
        ParamGroup::Drivers,
        ParamGroup::Communication,
        ParamGroup::System,
        ParamGroup::Units,
    ];
}

/// The shape of a parameter value
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ParamKind {
    /// One value. `ty` is the Rust type (`u32`, `f32`, `bool`, `&str`, `Real`...)
    Scalar { ty: String },
    /// One value per axis, each one overridden by `<NAME>_<AXIS>`. `ty` is the element type
    Vector { ty: String },
}

/// A default value
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(untagged)]
pub enum ParamValue {
    Scalar(String),
    /// Axis (lower-case) → value
    Vector(BTreeMap<String, String>),
}

/// One definition of a parameter in the sources, valid where `cfg` holds
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct ParamDefinition {
    /// Crate defining it
    #[serde(rename = "crate")]
    pub krate: String,
    /// Path of the file, relative to the checkout
    pub file: String,
    pub line: usize,
    /// Condition (in the crate's feature set) for this definition to be compiled
    #[serde(default)]
    pub cfg: Option<CfgExpr>,
    pub default: ParamValue,
    /// The documentation comment of the definition
    #[serde(default)]
    pub docs: String,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Param {
    /// The environment variable (vectors: the prefix of `<NAME>_<AXIS>`)
    pub name: String,
    pub kind: ParamKind,
    pub group: ParamGroup,
    pub label: String,
    #[serde(default)]
    pub unit: Option<String>,
    /// Shown only in the advanced view
    #[serde(default)]
    pub advanced: bool,
    /// Curated guidance shown next to the input
    #[serde(default)]
    pub help: Option<String>,
    /// Valid range of numeric values (every axis of a vector), when known
    #[serde(default)]
    pub min: Option<f64>,
    #[serde(default)]
    pub max: Option<f64>,
    /// Value of `[env]` in the firmware's `.cargo/config.toml`, which wins over the source
    /// defaults in a build of the checkout
    #[serde(default)]
    pub config_default: Option<String>,
    /// The value sizes a static buffer or queue: `studio-footprint` measures its cost per unit
    /// (see [crate::footprint])
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub footprint: bool,
    /// Another parameter whose value this one takes when not set (the hot-ends of the extra
    /// extruders take the first one's: the firmware's default, negative, says so)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inherits: Option<String>,
    pub definitions: Vec<ParamDefinition>,
}

impl Param {
    pub fn is_vector(&self) -> bool {
        matches!(self.kind, ParamKind::Vector { .. })
    }

    /// The definitions compiled in a build (crate features and target), the board crate ones
    /// first (they override the defaults of the common crates)
    pub fn active_definitions<'a>(
        &'a self,
        board: &Board,
        features: &ResolvedFeatures,
    ) -> Vec<&'a ParamDefinition> {
        let mut active: Vec<&'a ParamDefinition> = self
            .definitions
            .iter()
            .filter(|d| {
                if !(d.krate == board.crate_name || !d.krate.starts_with("printhor-hwi_")) {
                    return false;
                }
                if !features.is_crate_enabled(&d.krate) {
                    return false;
                }
                let env = board.cfg_env(features, &d.krate);
                d.cfg.as_ref().map(|c| c.eval(&env)).unwrap_or(true)
            })
            .collect();
        active.sort_by_key(|d| d.krate != board.crate_name);
        active
    }

    /// The effective default in a build: `[env]` of the checkout if any, else the source default
    pub fn effective_default(&self, board: &Board, features: &ResolvedFeatures) -> Option<ParamValue> {
        let active = self.active_definitions(board, features);
        let def = active.first()?;
        match (&self.config_default, &def.default) {
            (Some(v), ParamValue::Scalar(_)) => Some(ParamValue::Scalar(v.clone())),
            _ => Some(def.default.clone()),
        }
    }
}

impl Catalog {
    pub fn board(&self, id: &str) -> Option<&Board> {
        self.boards.iter().find(|b| b.id == id)
    }

    pub fn feature(&self, name: &str) -> Option<&Feature> {
        self.features.iter().find(|f| f.name == name)
    }

    pub fn param(&self, name: &str) -> Option<&Param> {
        self.params.iter().find(|p| p.name == name)
    }

    /// The board of a profile
    pub fn board_of_profile(&self, profile_id: &str) -> Option<&Board> {
        self.boards.iter().find(|b| b.profile(profile_id).is_some())
    }

    pub fn from_json(json: &str) -> Result<Self, serde_json::Error> {
        serde_json::from_str(json)
    }

    pub fn to_json(&self) -> Result<String, serde_json::Error> {
        serde_json::to_string_pretty(self)
    }

    /// The parameters taking part in a build (with at least one active definition)
    pub fn params_for<'a>(&'a self, board: &Board, features: &ResolvedFeatures) -> Vec<&'a Param> {
        self.params
            .iter()
            .filter(|p| !p.active_definitions(board, features).is_empty())
            .collect()
    }
}

/// The first sentence of a documentation comment (at most 220 characters): the short help of a
/// parameter without a curated one
pub fn docs_summary(docs: &str) -> Option<String> {
    let text = docs.trim();
    if text.is_empty() {
        return None;
    }
    let end = text.find(". ").map(|i| i + 1).unwrap_or(text.len());
    let mut end = end.min(220);
    while !text.is_char_boundary(end) {
        end -= 1;
    }
    Some(text[..end].to_string())
}

/// Whether a feature belongs to the native backend (the simulator, its tests and plotting tools):
/// never offered for a board, not even in the advanced view
pub fn is_native_only(name: &str) -> bool {
    matches!(name, "with-log" | "std" | "_arch" | "native" | "wip-tests")
        || name.starts_with("arch-")
        || name.starts_with("integration")
        || name.ends_with("plot-bin")
}

/// The texts of a catalog the studio shows, translated where shown ([crate::i18n::tr]): profile
/// labels, feature descriptions, parameter labels and help (the curated one, else the first
/// sentence of the documentation comment). Board names, units, identifiers and the rest of the
/// documentation comments of the sources (developer notes) stay as they are
pub fn translatable_texts(catalog: &Catalog) -> std::collections::BTreeSet<String> {
    let mut texts = std::collections::BTreeSet::new();
    for board in &catalog.boards {
        texts.extend(board.profiles.iter().map(|p| p.label.clone()));
        texts.extend(board.broken_features.values().cloned());
    }
    // The board and machine profiles are never shown as features
    // The glossary: the curated labels and the bindings made readable
    for board in &catalog.boards {
        texts.extend(board.resource_labels.values().cloned());
        texts.extend(board.conflicts.iter().map(|c| c.reason.clone()));
        texts.extend(board.extruder_conflicts.values().cloned());
        texts.extend(board.skip_defaults.iter().map(|c| c.reason.clone()));
        for method in &board.flash {
            if let FlashMethod::SdCard { variants, .. } = method {
                texts.extend(variants.iter().map(|v| v.label.clone()));
            }
        }
    }
    texts.extend(catalog.peripherals.iter().flat_map(|p| p.roles.iter().map(|r| role_text(r))));
    // The signals without a text of their own: their name made readable
    texts.extend(
        catalog
            .peripherals
            .iter()
            .flat_map(|p| p.signals.iter().flat_map(|s| s.split('/')))
            .filter(|s| !KNOWN_SIGNALS.contains(s))
            .map(role_text),
    );
    texts.extend(
        catalog
            .features
            .iter()
            .filter(|f| !matches!(f.group, FeatureGroup::Board | FeatureGroup::Machine) && !is_native_only(&f.name))
            .map(|f| f.description.clone()),
    );
    for param in &catalog.params {
        texts.insert(param.label.clone());
        match &param.help {
            Some(help) => {
                texts.insert(help.clone());
            }
            None => texts.extend(param.definitions.iter().filter_map(|d| docs_summary(&d.docs))),
        }
    }
    texts.retain(|t| !t.trim().is_empty());
    texts
}

#[cfg(test)]
mod native_only_tests {
    #[test]
    fn native_backend_features() {
        for f in ["with-log", "std", "_arch", "arch-std", "native", "integration-test", "integration-test-benchy", "s-plot-bin", "laser-plot-bin", "wip-tests"] {
            assert!(super::is_native_only(f), "{f}");
        }
        for f in ["with-defmt", "with-arcs", "motion-metrics", "mcu-bench"] {
            assert!(!super::is_native_only(f), "{f}");
        }
    }
}
