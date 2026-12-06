//! Flashing: the file each method takes and the steps the assistant shows.

use crate::catalog::{Board, FlashMethod, ImageFormat, SdEncryption, SdImage};
use crate::image::{Firmware, ImageError};

/// What the browser can do for a method (the UI enables the matching action)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BrowserAction {
    /// Write the file into a folder the user picks (SD card, USB drive): File System Access API,
    /// a download otherwise
    WriteToFolder,
    /// Run esptool over Web Serial
    Esptool,
    /// Nothing: the steps are run on a computer
    None,
}

pub struct FlashPlan {
    /// File name to write
    pub file_name: String,
    /// The image bytes
    pub bytes: Vec<u8>,
    pub action: BrowserAction,
    /// Steps for the user, in order
    pub steps: Vec<String>,
}

pub fn method_label(method: &FlashMethod) -> String {
    match method {
        FlashMethod::SdCard { .. } => crate::t!("SD card (board bootloader)"),
        FlashMethod::MassStorage { volume, .. } => crate::t!("USB drive {volume}", volume = volume),
        FlashMethod::Probe { .. } => crate::t!("Debug probe (probe-rs)"),
        FlashMethod::Esptool { .. } => crate::t!("Serial bootloader (esptool)"),
    }
}

/// Prepares the image and the steps of a flashing method. `sd_image`: the SD card image name the
/// user chose, for a bootloader whose name depends on the board variant (see
/// [FlashMethod::sd_image])
pub fn plan(board: &Board, method: &FlashMethod, firmware: &Firmware, sd_image: Option<&str>) -> Result<FlashPlan, ImageError> {
    let memory = &board.memory;
    Ok(match method {
        FlashMethod::SdCard { .. } => {
            let SdImage { file_name, renamed_to, encryption } = method.sd_image(sd_image).expect("an SD card method");
            FlashPlan {
                file_name: file_name.clone(),
                bytes: {
                    let mut bytes = firmware.to_bin(memory)?;
                    if let Some(SdEncryption::Mks) = encryption {
                        mks_encrypt(&mut bytes);
                    }
                    bytes
                },
                action: BrowserAction::WriteToFolder,
                steps: vec![
                    crate::t!("Power the board off and take its SD card out."),
                    crate::t!("Insert the card in this computer (FAT32 formatted)."),
                    crate::t!("Write `{file}` to the root of the card (the button below picks the card).", file = file_name),
                    crate::t!("Eject the card safely, put it back in the board and power it on."),
                    match renamed_to {
                        Some(done) => crate::t!(
                            "The bootloader flashes the firmware at boot (a few seconds) and renames the file to `{done}`: \
                             that rename confirms the update.",
                            done = done
                        ),
                        None => crate::t!("The bootloader flashes the firmware at boot (a few seconds)."),
                    },
                    crate::t!("Connect with the board console below: it checks the version (`M115`)."),
                ],
            }
        }
        FlashMethod::MassStorage { volume, format } => {
            let (file_name, bytes) = match format {
                ImageFormat::Bin => ("firmware.bin".to_string(), firmware.to_bin(memory)?),
                ImageFormat::Uf2 { family_id } => ("firmware.uf2".to_string(), firmware.to_uf2(memory, *family_id)?),
            };
            let mut steps = Vec::new();
            if matches!(format, ImageFormat::Uf2 { .. }) {
                let reset = board.usb.is_some_and(|u| u.reset_interface);
                steps.push(crate::t!(
                    "Put the board in bootloader mode: hold BOOTSEL (BOOT), press and release RESET, release BOOTSEL. \
                     A USB drive named `{volume}` appears.{reset}",
                    volume = volume,
                    reset = if reset {
                        crate::t!(" A running printhor reboots into it by itself: the \"Reboot into BOOTSEL\" button below \
                         (Chrome, Edge), or `picotool reboot -u -f --vid 0xc0de --pid 0xcafe`.")
                    } else {
                        String::new()
                    }
                ));
            } else {
                steps.push(crate::t!("Connect the board's ST-Link USB port: a USB drive named `{volume}` appears.", volume = volume));
            }
            steps.push(crate::t!("Write `{file}` to the `{volume}` drive (the button below picks it).", file = file_name, volume = volume));
            steps.push(crate::t!("The board flashes itself and restarts; the drive disappears or remounts."));
            steps.push(crate::t!("Connect with the board console below: it checks the version (`M115`)."));
            FlashPlan { file_name, bytes, action: BrowserAction::WriteToFolder, steps }
        }
        // A raw binary (a published build, no ELF): probe-rs places it at the application base
        FlashMethod::Probe { chip, .. } if firmware.raw => {
            let command = format!(
                "probe-rs download --chip {chip} --binary-format bin --base-address {base:#010x} firmware.bin",
                base = memory.app_base()
            );
            FlashPlan {
                file_name: "firmware.bin".into(),
                bytes: firmware.to_bin(memory)?,
                action: BrowserAction::None,
                steps: vec![
                    crate::t!("Connect the debug probe (ST-Link, CMSIS-DAP...) to the {chip}.", chip = chip),
                    crate::t!("Download `{file}` (the button below).", file = "firmware.bin"),
                    crate::t!("On a computer with probe-rs, run: `{command}`", command = command),
                ],
            }
        }
        FlashMethod::Probe { chip, command } => FlashPlan {
            file_name: "printhor.elf".into(),
            bytes: Vec::new(),
            action: BrowserAction::None,
            steps: vec![
                crate::t!("Connect the debug probe (ST-Link, CMSIS-DAP...) to the {chip}.", chip = chip),
                crate::t!("Download the ELF from the build page."),
                crate::t!("On a computer with probe-rs, run: `{command}`", command = command),
            ],
        },
        FlashMethod::Esptool { chip } => FlashPlan {
            file_name: "firmware.bin".into(),
            bytes: firmware.to_bin(memory)?,
            action: BrowserAction::Esptool,
            steps: vec![
                crate::t!("Connect the {chip} over USB and hold BOOT while pressing RESET to enter its serial bootloader.", chip = chip),
                crate::t!("Pick its serial port when asked, and keep the page open until flashing ends."),
            ],
        },
    })
}

/// The key of the MKS Robin Nano V1.x bootloaders (Marlin's `encrypt_mks`)
pub const MKS_KEY: [u8; 32] = [
    0xA3, 0xBD, 0xAD, 0x0D, 0x41, 0x11, 0xBB, 0x8D, 0xDC, 0x80, 0x2D, 0xD0, 0xD2, 0xC4, 0x9B, 0x1E, 0x26, 0xEB, 0xE3,
    0x33, 0x4A, 0x15, 0xE4, 0x0A, 0xB3, 0xB1, 0x3C, 0x93, 0xBB, 0xAF, 0xF7, 0x3E,
];

/// Encrypts an image for the MKS Robin Nano V1.x bootloaders, as Marlin's `encrypt_mks`: the bytes
/// 320..31040 XOR the key (by position modulo 32). Its own inverse
pub fn mks_encrypt(bytes: &mut [u8]) {
    let end = bytes.len().min(31040);
    for (position, byte) in bytes.iter_mut().enumerate().take(end).skip(320) {
        *byte ^= MKS_KEY[position & 31];
    }
}

/// What to tell after writing the image into a folder (SD card), given what was there: a file of
/// the same name (`replaced`) and the other images at its root
pub fn write_notes(method: &FlashMethod, written: &str, replaced: bool, others: &[String]) -> Vec<String> {
    let FlashMethod::SdCard { .. } = method else { return Vec::new() };
    let mut notes = Vec::new();
    if replaced {
        notes.push(crate::t!(
            "A `{written}` was already on the card: the bootloader had not flashed it (the card must be in the board \
             when it powers on). It was replaced.",
            written = written
        ));
    }
    let (flashed, images): (Vec<&String>, Vec<&String>) =
        others.iter().filter(|n| !n.eq_ignore_ascii_case(written)).partition(|n| n.to_ascii_lowercase().ends_with(".cur"));
    if !flashed.is_empty() {
        notes.push(crate::t!(
            "{files} is the image flashed last time (the bootloader renames it): it can stay.",
            files = flashed.iter().map(|n| format!("`{n}`")).collect::<Vec<_>>().join(", ")
        ));
    }
    if !images.is_empty() {
        notes.push(crate::t!(
            "Other images are on the card: {files}. Remove them: the bootloader may take one of them instead.",
            files = images.iter().map(|n| format!("`{n}`")).collect::<Vec<_>>().join(", ")
        ));
    }
    notes
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::catalog::UF2_FAMILY_RP2040;
    use crate::spec::tests::catalog;

    #[test]
    fn plans_for_each_method() {
        let catalog = catalog();
        let mut board = catalog.boards[0].clone();
        let bytes = crate::image::tests::elf(object::elf::EM_ARM.0, &[(0x0800_2000, 0x0800_2000, &[1, 2, 3, 4], 4)]);
        let fw = Firmware::from_elf(&bytes).unwrap();

        let sd = plan(&board, &board.flash[0].clone(), &fw, None).unwrap();
        assert_eq!((sd.file_name.as_str(), sd.bytes.as_slice(), sd.action), ("firmware.bin", &[1u8, 2, 3, 4][..], BrowserAction::WriteToFolder));
        assert!(sd.steps.iter().any(|s| s.contains("FIRMWARE.CUR")));

        board.memory.app_offset = 0x2000;
        let uf2 = plan(&board, &FlashMethod::MassStorage { volume: "RPI-RP2".into(), format: ImageFormat::Uf2 { family_id: UF2_FAMILY_RP2040 } }, &fw, None).unwrap();
        assert_eq!(uf2.file_name, "firmware.uf2");
        assert_eq!(uf2.bytes.len(), 512);

        let probe_method = FlashMethod::Probe { chip: "STM32G0B1RETx".into(), command: "probe-rs run".into() };
        let probe = plan(&board, &probe_method, &fw, None).unwrap();
        assert_eq!(probe.action, BrowserAction::None);
        assert!(probe.bytes.is_empty() && probe.steps.iter().any(|s| s.contains("probe-rs run")));
        // A published build (a raw binary): its image and where it goes
        let mut bin = 0x2002_0000u32.to_le_bytes().to_vec();
        bin.extend_from_slice(&0x0800_2009u32.to_le_bytes());
        bin.extend_from_slice(&[7; 8]);
        let raw = Firmware::from_bin(&bin, &board.memory, None).unwrap();
        let probe = plan(&board, &probe_method, &raw, None).unwrap();
        assert_eq!((probe.file_name.as_str(), probe.bytes.as_slice()), ("firmware.bin", bin.as_slice()));
        assert!(probe.steps.iter().any(|s| s.contains("--binary-format bin --base-address 0x08002000 firmware.bin")), "{:?}", probe.steps);
        assert_eq!(method_label(&board.flash[0]), "SD card (board bootloader)");
    }

    /// The MKS V1.x image: the vector table and the end are as linked, the rest XOR the key
    #[test]
    fn mks_encryption() {
        let plain: Vec<u8> = (0..40_000u32).map(|i| (i % 251) as u8).collect();
        let mut image = plain.clone();
        mks_encrypt(&mut image);
        assert_eq!(&image[..320], &plain[..320], "the start is left as is");
        assert_eq!(&image[31040..], &plain[31040..], "the end too");
        assert_eq!(image[320], plain[320] ^ MKS_KEY[0]);
        assert_eq!(image[351], plain[351] ^ MKS_KEY[31]);
        assert_eq!(image[31039], plain[31039] ^ MKS_KEY[31039 & 31]);
        mks_encrypt(&mut image);
        assert_eq!(image, plain, "its own inverse");
        // Shorter than the range
        let mut short = vec![0u8; 400];
        mks_encrypt(&mut short);
        assert_eq!(short[399], MKS_KEY[399 & 31]);
    }

    #[test]
    fn notes_after_writing_to_a_card() {
        let sd = FlashMethod::SdCard { file_name: "firmware.bin".into(), renamed_to: Some("FIRMWARE.CUR".into()), encryption: None, variants: Vec::new() };
        assert!(write_notes(&sd, "firmware.bin", false, &[]).is_empty());
        let notes = write_notes(&sd, "firmware.bin", true, &["FIRMWARE.CUR".into(), "Robin_nano_v3.bin".into()]);
        assert_eq!(notes.len(), 3, "{notes:?}");
        assert!(notes[0].contains("had not flashed it"));
        assert!(notes[1].contains("`FIRMWARE.CUR` is the image flashed last time"));
        assert!(notes[2].contains("`Robin_nano_v3.bin`"));
        // A USB drive shows files of its own (CURRENT.UF2): nothing to say
        let drive = FlashMethod::MassStorage { volume: "RPI-RP2".into(), format: ImageFormat::Uf2 { family_id: 1 } };
        assert!(write_notes(&drive, "firmware.uf2", false, &["CURRENT.UF2".into()]).is_empty());
    }
}
