//! Curated data, not derivable from the sources: `catalog/boards.toml` (the boards: MCU, target,
//! memory layout, flashing) and `catalog/params.toml` (labels, units, ranges and help of the
//! parameters, overriding the name heuristics).

use std::collections::BTreeMap;
use std::path::Path;

use serde::Deserialize;
use studio_core::catalog::{Board, ParamGroup};

use crate::ExtractError;

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct BoardsFile {
    #[serde(default)]
    board: Vec<Board>,
}

/// Per-parameter overrides (`[params.NAME]`)
#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ParamOverride {
    pub label: Option<String>,
    pub unit: Option<String>,
    pub group: Option<ParamGroup>,
    pub advanced: Option<bool>,
    pub help: Option<String>,
    pub min: Option<f64>,
    pub max: Option<f64>,
    /// The value sizes a static buffer or queue (its RAM cost is measured by `studio-footprint`)
    pub footprint: Option<bool>,
    /// Another parameter whose value it takes when not set (its firmware default, negative, says so)
    pub inherits: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct ParamsFile {
    #[serde(default)]
    params: BTreeMap<String, ParamOverride>,
}

pub fn parse_boards(text: &str) -> Result<Vec<Board>, String> {
    toml::from_str::<BoardsFile>(text).map(|f| f.board).map_err(|e| e.to_string())
}

pub fn parse_params(text: &str) -> Result<BTreeMap<String, ParamOverride>, String> {
    toml::from_str::<ParamsFile>(text).map(|f| f.params).map_err(|e| e.to_string())
}

pub fn read_boards(path: &Path) -> Result<Vec<Board>, ExtractError> {
    let text = std::fs::read_to_string(path).map_err(|e| ExtractError::io(path, e))?;
    parse_boards(&text).map_err(|message| ExtractError::Curated { path: path.display().to_string(), message })
}

/// A missing `params.toml` means no overrides
pub fn read_params(path: &Path) -> Result<BTreeMap<String, ParamOverride>, ExtractError> {
    if !path.exists() {
        return Ok(BTreeMap::new());
    }
    let text = std::fs::read_to_string(path).map_err(|e| ExtractError::io(path, e))?;
    parse_params(&text).map_err(|message| ExtractError::Curated { path: path.display().to_string(), message })
}

#[cfg(test)]
mod tests {
    use super::*;
    use studio_core::catalog::{FlashMethod, ImageFormat, Maturity};

    #[test]
    fn parses_boards_with_every_flash_method() {
        let boards = parse_boards(
            r#"
[[board]]
id = "pico"
label = "Pico"
vendor = "Raspberry Pi"
mcu = "RP2040"
core = "Dual Cortex-M0+"
target = "thumbv6m-none-eabi"
status = "almost_functional"
crate_name = "printhor-hwi_rp_2040"
cfg_board = "rp-2040"
profiles = [{ id = "rp-2040", features = ["rp-2040"], label = "CNC" }]
memory = { flash_base = 0x10000000, flash_size = 0x200000, app_offset = 0, ram_size = 0x42000 }
flash = [
    { kind = "mass_storage", volume = "RPI-RP2", format = { uf2 = { family_id = 0xe48bff56 } } },
    { kind = "sd_card", file_name = "firmware.bin", renamed_to = "FIRMWARE.CUR" },
    { kind = "probe", chip = "RP2040", command = "probe-rs download --chip RP2040 printhor" },
    { kind = "esptool", chip = "esp32s3" },
    { kind = "mass_storage", volume = "NODE_L476RG", format = "bin" },
]
"#,
        )
        .unwrap();
        let b = &boards[0];
        assert_eq!(b.status, Maturity::AlmostFunctional);
        assert_eq!(b.profiles[0].features, ["rp-2040"]);
        assert_eq!(b.memory.flash_size, 2 * 1024 * 1024);
        assert_eq!(
            b.flash[0],
            FlashMethod::MassStorage { volume: "RPI-RP2".into(), format: ImageFormat::Uf2 { family_id: 0xe48b_ff56 } }
        );
        assert_eq!(b.flash[4], FlashMethod::MassStorage { volume: "NODE_L476RG".into(), format: ImageFormat::Bin });
    }

    #[test]
    fn parses_param_overrides_and_rejects_unknown_keys() {
        let params = parse_params(
            "[params.STEP_PLANNER_CLOCK_FREQUENCY]\nlabel = \"Step clock\"\ngroup = \"motion_timing\"\nmin = 1000\n",
        )
        .unwrap();
        let p = &params["STEP_PLANNER_CLOCK_FREQUENCY"];
        assert_eq!(p.label.as_deref(), Some("Step clock"));
        assert_eq!(p.group, Some(ParamGroup::MotionTiming));
        assert_eq!(p.min, Some(1000.0));
        assert!(parse_params("[params.X]\nlabl = \"typo\"\n").is_err());
    }
}
