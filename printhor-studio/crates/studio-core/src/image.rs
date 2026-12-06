//! Firmware images: the ELF produced by cargo, or a raw binary from the application base address
//! (the published builds), turned into what a board takes (a raw binary from that base, or UF2
//! blocks), with a size report.

use object::elf::{EM_ARM, FileHeader32, PF_X, PT_LOAD, SHF_ALLOC, SHF_EXECINSTR, SHT_NOBITS};
use object::read::elf::{FileHeader, ProgramHeader, SectionHeader};
use object::Endianness;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

use crate::catalog::Memory;

#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
pub enum ImageError {
    #[error("not a 32-bit ELF file: {0}")]
    NotElf(String),
    #[error("the ELF is for machine {0}, not ARM")]
    WrongMachine(u16),
    #[error("the ELF has nothing to load")]
    Empty,
    #[error(
        "a segment loads at {addr:#010x}, below the application base {base:#010x}: the firmware was linked for \
         another memory layout (bootloader offset?)"
    )]
    BelowBase { addr: u32, base: u32 },
    #[error("the image needs {size} bytes, more than the {capacity} bytes of flash left for it")]
    TooLarge { size: usize, capacity: usize },
    #[error(
        "the binary has no vector table at the application base {base:#010x} (the stack in RAM, the reset handler \
         in the image): not a firmware for this board, or linked for another memory layout (bootloader offset?)"
    )]
    NoVectorTable { base: u32 },
}

/// A loadable segment of the firmware
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Segment {
    /// Load (physical) address: where it is stored in flash
    pub load_addr: u32,
    /// Run (virtual) address: where it lives at run time (RAM for `.data`)
    pub run_addr: u32,
    /// Bytes stored in flash
    pub data: Vec<u8>,
    /// Size in memory (bigger than `data` for `.bss`)
    pub mem_size: u32,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Firmware {
    pub entry: u32,
    pub segments: Vec<Segment>,
    /// A raw binary placed at the application base of the board ([Firmware::from_bin]): its
    /// address comes from the catalog, not from the image, and its static RAM from its build, when
    /// told ([Firmware::static_ram_known])
    pub raw: bool,
    /// Where the code that runs from flash ends (`__etext`): an ELF tells it, a raw binary only
    /// when its build did ([Firmware::with_code_size])
    pub code_end: Option<u32>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq, Eq)]
pub struct SizeReport {
    /// Bytes from the application base to the end of the image
    pub flash_bytes: u32,
    /// Bytes from the application base to the end of the code (`.text`, without the constant data
    /// and the initial values of `.data` after it): `None` when unknown (a raw binary whose build
    /// did not tell it)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub code_bytes: Option<u32>,
    /// Statically allocated RAM (data + bss)
    pub ram_bytes: u32,
    pub flash_capacity: u32,
    pub ram_capacity: u32,
}

/// The kind of a file the user loads
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FileKind {
    Elf,
    Uf2,
    /// Anything else: taken as a raw binary
    Bin,
}

pub fn detect(bytes: &[u8]) -> FileKind {
    if bytes.starts_with(b"\x7fELF") {
        FileKind::Elf
    } else if bytes.len() >= 512 && bytes[..8] == UF2_MAGIC_START {
        FileKind::Uf2
    } else {
        FileKind::Bin
    }
}

/// RAM of the supported MCUs (STM32 SRAM and RP2040 striped SRAM)
const RAM_START: u32 = 0x2000_0000;
const RAM_END: u32 = 0x4000_0000;
/// The second stage bootloader of the RP2040 (`boot2`): the first 256 bytes of its image, the
/// vector table after it
const BOOT2_SIZE: usize = 256;

impl Firmware {
    /// Reads the loadable segments of an ARM ELF, and where its code ends: its executable sections
    /// in flash, else (no section headers) its executable segments there
    pub fn from_elf(bytes: &[u8]) -> Result<Self, ImageError> {
        let header = FileHeader32::<Endianness>::parse(bytes).map_err(|e| ImageError::NotElf(e.to_string()))?;
        let endian = header.endian().map_err(|e| ImageError::NotElf(e.to_string()))?;
        let machine = header.e_machine(endian);
        if machine != EM_ARM {
            return Err(ImageError::WrongMachine(machine.0));
        }
        let program_headers = header.program_headers(endian, bytes).map_err(|e| ImageError::NotElf(e.to_string()))?;
        let mut segments = Vec::new();
        for ph in program_headers {
            if ph.p_type(endian) != PT_LOAD || ph.p_memsz(endian) == 0 {
                continue;
            }
            let data = ph.data(endian, bytes).map_err(|_| ImageError::NotElf("truncated segment".into()))?;
            segments.push(Segment {
                load_addr: ph.p_paddr(endian),
                run_addr: ph.p_vaddr(endian),
                data: data.to_vec(),
                mem_size: ph.p_memsz(endian),
            });
        }
        if segments.iter().all(|s| s.data.is_empty()) {
            return Err(ImageError::Empty);
        }
        segments.sort_by_key(|s| s.load_addr);
        let in_flash = |addr: u32| !(RAM_START..RAM_END).contains(&addr);
        let executable = SHF_ALLOC | SHF_EXECINSTR;
        let sections = header.section_headers(endian, bytes).map_err(|e| ImageError::NotElf(e.to_string()))?;
        let code_end = sections
            .iter()
            .filter(|s| s.sh_flags(endian) & executable == executable && s.sh_type(endian) != SHT_NOBITS)
            .filter(|s| s.sh_size(endian) > 0 && in_flash(s.sh_addr(endian)))
            .map(|s| s.sh_addr(endian) + s.sh_size(endian))
            .max()
            .or_else(|| {
                program_headers
                    .iter()
                    .filter(|ph| ph.p_type(endian) == PT_LOAD && ph.p_flags(endian) & PF_X == PF_X)
                    .filter(|ph| ph.p_filesz(endian) > 0 && in_flash(ph.p_vaddr(endian)))
                    .map(|ph| ph.p_paddr(endian) + ph.p_filesz(endian))
                    .max()
            });
        Ok(Firmware { entry: header.e_entry(endian), segments, raw: false, code_end })
    }

    /// A raw binary (`objcopy -O binary`, as the published builds), placed at the application base
    /// of the board. Checked to start there with a vector table (on the RP2040, after its second
    /// stage bootloader): the initial stack in RAM, the reset handler (Thumb) inside the image. It
    /// does not tell its static RAM (`.data` and `.bss`): `static_ram`, when its build measured it,
    /// is a segment that lives in RAM only (as `.bss`)
    pub fn from_bin(bytes: &[u8], memory: &Memory, static_ram: Option<u32>) -> Result<Self, ImageError> {
        if bytes.is_empty() {
            return Err(ImageError::Empty);
        }
        if bytes.len() > memory.app_capacity() as usize {
            return Err(ImageError::TooLarge { size: bytes.len(), capacity: memory.app_capacity() as usize });
        }
        let base = memory.app_base();
        let end = base + bytes.len() as u32;
        let word = |offset: usize| bytes.get(offset..offset + 4).and_then(|w| w.try_into().ok()).map(u32::from_le_bytes);
        let entry = [0, BOOT2_SIZE]
            .into_iter()
            .find_map(|table| {
                let (stack, reset) = (word(table)?, word(table + 4)?);
                let plausible = stack > RAM_START && stack <= RAM_END && reset & 1 == 1 && (base..end).contains(&(reset & !1));
                plausible.then_some(reset)
            })
            .ok_or(ImageError::NoVectorTable { base })?;
        let mut segments = vec![Segment { load_addr: base, run_addr: base, data: bytes.to_vec(), mem_size: bytes.len() as u32 }];
        if let Some(ram) = static_ram.filter(|ram| *ram > 0) {
            segments.push(Segment { load_addr: RAM_START, run_addr: RAM_START, data: Vec::new(), mem_size: ram });
        }
        Ok(Firmware { entry, segments, raw: true, code_end: None })
    }

    /// A raw binary whose build told where its code ends (`code`: bytes from the application base
    /// to the end of `.text`, the `Code:` of its description). An ELF keeps what it tells
    pub fn with_code_size(mut self, memory: &Memory, code: Option<u32>) -> Self {
        if self.raw {
            self.code_end = code.map(|code| memory.app_base() + code);
        }
        self
    }

    /// Whether [Firmware::size_report] knows the static RAM: from an ELF, or a raw binary whose
    /// build told it
    pub fn static_ram_known(&self) -> bool {
        !self.raw || self.segments.iter().any(|s| s.data.is_empty() && (RAM_START..RAM_END).contains(&s.run_addr))
    }

    /// The segments stored in flash (with bytes to store)
    fn stored(&self) -> impl Iterator<Item = &Segment> {
        self.segments.iter().filter(|s| !s.data.is_empty())
    }

    pub fn size_report(&self, memory: &Memory) -> SizeReport {
        let base = memory.app_base();
        let end = self.stored().map(|s| s.load_addr + s.data.len() as u32).max().unwrap_or(base);
        let ram_bytes = self
            .segments
            .iter()
            .filter(|s| (RAM_START..RAM_END).contains(&s.run_addr))
            .map(|s| s.mem_size)
            .sum();
        SizeReport {
            flash_bytes: end.saturating_sub(base),
            code_bytes: self.code_end.map(|code| code.saturating_sub(base)),
            ram_bytes,
            flash_capacity: memory.app_capacity(),
            ram_capacity: memory.ram_size,
        }
    }

    /// A raw binary starting at the application base (gaps filled with `0xFF`, erased flash)
    pub fn to_bin(&self, memory: &Memory) -> Result<Vec<u8>, ImageError> {
        let base = memory.app_base();
        let mut image: Vec<u8> = Vec::new();
        for segment in self.stored() {
            if segment.load_addr < base {
                return Err(ImageError::BelowBase { addr: segment.load_addr, base });
            }
            let offset = (segment.load_addr - base) as usize;
            let end = offset + segment.data.len();
            if end > memory.app_capacity() as usize {
                return Err(ImageError::TooLarge { size: end, capacity: memory.app_capacity() as usize });
            }
            if image.len() < end {
                image.resize(end, 0xFF);
            }
            image[offset..end].copy_from_slice(&segment.data);
        }
        Ok(image)
    }

    /// UF2 blocks (256 bytes of payload each) for the given family
    pub fn to_uf2(&self, memory: &Memory, family_id: u32) -> Result<Vec<u8>, ImageError> {
        let base = memory.app_base();
        // 256-byte pages touched by the image; the rest of a touched page is zero (as elf2uf2)
        let mut pages: BTreeMap<u32, [u8; UF2_PAYLOAD]> = BTreeMap::new();
        for segment in self.stored() {
            if segment.load_addr < base {
                return Err(ImageError::BelowBase { addr: segment.load_addr, base });
            }
            let end = (segment.load_addr - base) as usize + segment.data.len();
            if end > memory.app_capacity() as usize {
                return Err(ImageError::TooLarge { size: end, capacity: memory.app_capacity() as usize });
            }
            for (i, byte) in segment.data.iter().enumerate() {
                let addr = segment.load_addr + i as u32;
                let page = addr & !(UF2_PAYLOAD as u32 - 1);
                pages.entry(page).or_insert([0u8; UF2_PAYLOAD])[(addr - page) as usize] = *byte;
            }
        }
        Ok(uf2_blocks(&pages, family_id))
    }
}

/// A raw binary loaded by the user, placed at the application base
pub fn bin_to_uf2(bin: &[u8], base: u32, family_id: u32) -> Vec<u8> {
    let mut pages = BTreeMap::new();
    for (i, chunk) in bin.chunks(UF2_PAYLOAD).enumerate() {
        let mut page = [0u8; UF2_PAYLOAD];
        page[..chunk.len()].copy_from_slice(chunk);
        pages.insert(base + (i * UF2_PAYLOAD) as u32, page);
    }
    uf2_blocks(&pages, family_id)
}

const UF2_PAYLOAD: usize = 256;
const UF2_MAGIC_START: [u8; 8] = [0x55, 0x46, 0x32, 0x0A, 0x57, 0x51, 0x5D, 0x9E];
const UF2_MAGIC_END: u32 = 0x0AB1_6F30;
const UF2_FLAG_FAMILY_ID: u32 = 0x0000_2000;

fn uf2_blocks(pages: &BTreeMap<u32, [u8; UF2_PAYLOAD]>, family_id: u32) -> Vec<u8> {
    let count = pages.len() as u32;
    let mut out = Vec::with_capacity(pages.len() * 512);
    for (number, (addr, payload)) in pages.iter().enumerate() {
        let mut block = [0u8; 512];
        block[0..8].copy_from_slice(&UF2_MAGIC_START);
        let words = [UF2_FLAG_FAMILY_ID, *addr, UF2_PAYLOAD as u32, number as u32, count, family_id];
        for (i, word) in words.iter().enumerate() {
            block[8 + i * 4..12 + i * 4].copy_from_slice(&word.to_le_bytes());
        }
        block[32..32 + UF2_PAYLOAD].copy_from_slice(payload);
        block[508..512].copy_from_slice(&UF2_MAGIC_END.to_le_bytes());
        out.extend_from_slice(&block);
    }
    out
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::catalog::UF2_FAMILY_RP2040;

    const SKR: Memory = Memory { flash_base: 0x0800_0000, flash_size: 512 * 1024, app_offset: 8 * 1024, ram_size: 128 * 1024 };

    /// A minimal little-endian ARM ELF with the given PT_LOAD segments (paddr, vaddr, data, memsz),
    /// all of them executable, and no section headers
    pub(crate) fn elf(machine: u16, segments: &[(u32, u32, &[u8], u32)]) -> Vec<u8> {
        elf_with_sections(machine, segments, &[])
    }

    /// [elf] with section headers (type, flags, addr, size) after a null one
    fn elf_with_sections(
        machine: u16,
        segments: &[(u32, u32, &[u8], u32)],
        sections: &[(object::elf::SectionType, object::elf::SectionFlags, u32, u32)],
    ) -> Vec<u8> {
        let phoff = 52u32;
        let data_start = phoff + 32 * segments.len() as u32;
        let shoff = data_start + segments.iter().map(|s| s.2.len() as u32).sum::<u32>();
        let mut out = Vec::new();
        out.extend_from_slice(b"\x7fELF\x01\x01\x01\0\0\0\0\0\0\0\0\0");
        let half = |v: u16| v.to_le_bytes();
        let word = |v: u32| v.to_le_bytes();
        out.extend_from_slice(&half(2)); // ET_EXEC
        out.extend_from_slice(&half(machine));
        out.extend_from_slice(&word(1)); // version
        out.extend_from_slice(&word(SKR.app_base() + 0x101)); // entry
        out.extend_from_slice(&word(phoff));
        out.extend_from_slice(&word(if sections.is_empty() { 0 } else { shoff }));
        out.extend_from_slice(&word(0x0500_0200)); // flags
        out.extend_from_slice(&half(52));
        out.extend_from_slice(&half(32));
        out.extend_from_slice(&half(segments.len() as u16));
        out.extend_from_slice(&half(40));
        out.extend_from_slice(&half(if sections.is_empty() { 0 } else { sections.len() as u16 + 1 }));
        out.extend_from_slice(&half(0));
        let mut offset = data_start;
        for (paddr, vaddr, data, memsz) in segments {
            for v in [1u32, offset, *vaddr, *paddr, data.len() as u32, *memsz, 5, 4] {
                out.extend_from_slice(&word(v));
            }
            offset += data.len() as u32;
        }
        for (_, _, data, _) in segments {
            out.extend_from_slice(data);
        }
        if !sections.is_empty() {
            out.extend_from_slice(&[0u8; 40]);
        }
        for (kind, flags, addr, size) in sections {
            for v in [0u32, kind.0, flags.0 as u32, *addr, 0, *size, 0, 0, 4, 0] {
                out.extend_from_slice(&word(v));
            }
        }
        out
    }

    fn firmware() -> Firmware {
        let text = [0xAAu8; 300];
        let data = [0xBBu8; 8];
        let bytes = elf(
            EM_ARM.0,
            &[
                (0x0800_2000, 0x0800_2000, &text, 300),
                // .data: stored after .text with a gap, runs in RAM
                (0x0800_2200, 0x2000_0000, &data, 8),
                // .bss: nothing stored
                (0x2000_0008, 0x2000_0008, &[], 1024),
            ],
        );
        assert_eq!(detect(&bytes), FileKind::Elf);
        Firmware::from_elf(&bytes).unwrap()
    }

    #[test]
    fn reads_the_segments() {
        let fw = firmware();
        assert_eq!(fw.entry, 0x0800_2101);
        assert_eq!(fw.segments.len(), 3);
        let report = fw.size_report(&SKR);
        assert_eq!(report.flash_bytes, 0x208);
        assert_eq!(report.ram_bytes, 1032);
        assert_eq!(report.flash_capacity, 504 * 1024);
        // No section headers: the executable segment in flash (not .data, run from RAM)
        assert_eq!(report.code_bytes, Some(300));
    }

    /// The code ends with `.text`: the constant data and the initial values of `.data` after it,
    /// and the code copied to RAM, are not code in flash
    #[test]
    fn the_code_ends_with_its_executable_sections() {
        use object::elf::{SHF_WRITE, SHT_PROGBITS};
        let image = [0xAAu8; 0x400];
        let data = [0xBBu8; 0x20];
        let segments: [(u32, u32, &[u8], u32); 2] = [(0x0800_2000, 0x0800_2000, &image, 0x400), (0x0800_2400, 0x2000_0000, &data, 0x20)];
        let sections = [
            (SHT_PROGBITS, SHF_ALLOC, 0x0800_2000, 0xC0),                 // .vector_table
            (SHT_PROGBITS, SHF_ALLOC | SHF_EXECINSTR, 0x0800_20C0, 0x200), // .text
            (SHT_PROGBITS, SHF_ALLOC, 0x0800_22C0, 0x140),                // .rodata
            (SHT_PROGBITS, SHF_ALLOC | SHF_WRITE, 0x2000_0000, 0x10),      // .data
            (SHT_PROGBITS, SHF_ALLOC | SHF_EXECINSTR | SHF_WRITE, 0x2000_0010, 0x10), // .data.ramfunc
            (SHT_NOBITS, SHF_ALLOC | SHF_WRITE, 0x2000_0020, 0x100),       // .bss
        ];
        let fw = Firmware::from_elf(&elf_with_sections(EM_ARM.0, &segments, &sections)).unwrap();
        assert_eq!(fw.code_end, Some(0x0800_22C0));
        let report = fw.size_report(&SKR);
        assert_eq!((report.flash_bytes, report.code_bytes), (0x420, Some(0x2C0)));
        // Without the sections: the whole executable segment
        assert_eq!(Firmware::from_elf(&elf(EM_ARM.0, &segments)).unwrap().size_report(&SKR).code_bytes, Some(0x400));
    }

    #[test]
    fn flattens_to_bin_from_the_application_base() {
        let bin = firmware().to_bin(&SKR).unwrap();
        assert_eq!(bin.len(), 0x208);
        assert!(bin[..300].iter().all(|b| *b == 0xAA));
        assert!(bin[300..0x200].iter().all(|b| *b == 0xFF));
        assert!(bin[0x200..].iter().all(|b| *b == 0xBB));
        assert_eq!(detect(&bin), FileKind::Bin);
    }

    #[test]
    fn rejects_images_linked_for_another_layout_or_too_big() {
        let without_bootloader = Memory { app_offset: 0, ..SKR };
        let fw = Firmware::from_elf(&elf(EM_ARM.0, &[(0x0800_0000, 0x0800_0000, &[1, 2, 3], 3)])).unwrap();
        assert!(matches!(fw.to_bin(&SKR), Err(ImageError::BelowBase { .. })));
        assert_eq!(fw.to_bin(&without_bootloader).unwrap(), [1, 2, 3]);
        let tiny = Memory { flash_size: 8 * 1024 + 100, ..SKR };
        assert!(matches!(firmware().to_bin(&tiny), Err(ImageError::TooLarge { .. })));
        assert!(matches!(Firmware::from_elf(b"nope"), Err(ImageError::NotElf(_))));
        assert!(matches!(Firmware::from_elf(&elf(62, &[(0, 0, &[1], 1)])), Err(ImageError::WrongMachine(62))));
    }

    /// A raw binary of the SKR (application base 0x08002000): its vector table, then code
    fn skr_bin() -> Vec<u8> {
        let mut bin = Vec::new();
        bin.extend_from_slice(&0x2002_0000u32.to_le_bytes());
        bin.extend_from_slice(&0x0800_2101u32.to_le_bytes());
        bin.resize(0x208, 0xAA);
        bin
    }

    #[test]
    fn a_raw_binary_is_placed_at_the_application_base() {
        let bin = skr_bin();
        let fw = Firmware::from_bin(&bin, &SKR, Some(1032)).unwrap();
        assert!(fw.raw && fw.static_ram_known());
        assert_eq!(fw.entry, 0x0800_2101);
        assert_eq!(fw.to_bin(&SKR).unwrap(), bin);
        let report = fw.size_report(&SKR);
        assert_eq!((report.flash_bytes, report.ram_bytes, report.code_bytes), (0x208, 1032, None));
        // Where its code ends, told by its build
        assert_eq!(fw.with_code_size(&SKR, Some(0x180)).size_report(&SKR).code_bytes, Some(0x180));
        // Without the static RAM of its build: unknown
        let fw = Firmware::from_bin(&bin, &SKR, None).unwrap();
        assert!(!fw.static_ram_known());
        assert_eq!(fw.size_report(&SKR).ram_bytes, 0);
        assert!(firmware().static_ram_known());
        // An ELF tells it itself
        assert_eq!(firmware().with_code_size(&SKR, Some(4)).size_report(&SKR).code_bytes, Some(300));
    }

    #[test]
    fn a_raw_binary_must_start_with_the_vector_table_of_its_base() {
        // Linked without the bootloader (0x08000000): its reset handler is not in the image at 0x08002000
        let mut other = skr_bin();
        other[4..8].copy_from_slice(&0x0800_0101u32.to_le_bytes());
        assert!(matches!(Firmware::from_bin(&other, &SKR, None), Err(ImageError::NoVectorTable { base: 0x0800_2000 })));
        assert!(matches!(Firmware::from_bin(b"UF2\n", &SKR, None), Err(ImageError::NoVectorTable { .. })));
        assert!(matches!(Firmware::from_bin(&[], &SKR, None), Err(ImageError::Empty)));
        let tiny = Memory { flash_size: 8 * 1024 + 100, ..SKR };
        assert!(matches!(Firmware::from_bin(&skr_bin(), &tiny, None), Err(ImageError::TooLarge { .. })));
        // The RP2040: the vector table after the 256 bytes of boot2
        let pico = Memory { flash_base: 0x1000_0000, flash_size: 2048 * 1024, app_offset: 0, ram_size: 264 * 1024 };
        let mut bin = vec![0x11u8; 256];
        bin.extend_from_slice(&0x2004_2000u32.to_le_bytes());
        bin.extend_from_slice(&0x1000_01C1u32.to_le_bytes());
        bin.resize(556, 0x22);
        let fw = Firmware::from_bin(&bin, &pico, None).unwrap();
        assert_eq!(fw.entry, 0x1000_01C1);
        assert_eq!(fw.to_uf2(&pico, UF2_FAMILY_RP2040).unwrap().len(), 3 * 512);
    }

    #[test]
    fn uf2_blocks_cover_the_touched_pages() {
        let pico = Memory { flash_base: 0x1000_0000, flash_size: 2048 * 1024, app_offset: 0, ram_size: 264 * 1024 };
        let boot2 = [0x11u8; 256];
        let text = [0x22u8; 300];
        let fw = Firmware::from_elf(&elf(
            EM_ARM.0,
            &[(0x1000_0000, 0x1000_0000, &boot2, 256), (0x1000_0100, 0x1000_0100, &text, 300)],
        ))
        .unwrap();
        let uf2 = fw.to_uf2(&pico, UF2_FAMILY_RP2040).unwrap();
        assert_eq!(detect(&uf2), FileKind::Uf2);
        // 256 + 300 bytes: 3 pages
        assert_eq!(uf2.len(), 3 * 512);
        let word = |block: usize, i: usize| {
            let at = block * 512 + i * 4;
            u32::from_le_bytes(uf2[at..at + 4].try_into().unwrap())
        };
        for block in 0..3 {
            assert_eq!(word(block, 0), 0x0A32_4655);
            assert_eq!(word(block, 1), 0x9E5D_5157);
            assert_eq!(word(block, 2), UF2_FLAG_FAMILY_ID);
            assert_eq!(word(block, 3), 0x1000_0000 + 256 * block as u32);
            assert_eq!(word(block, 4), 256);
            assert_eq!(word(block, 5), block as u32);
            assert_eq!(word(block, 6), 3);
            assert_eq!(word(block, 7), UF2_FAMILY_RP2040);
            assert_eq!(word(block, 127), UF2_MAGIC_END);
        }
        // The last page: 44 bytes of text, then zeros
        assert_eq!(uf2[2 * 512 + 32 + 43], 0x22);
        assert_eq!(uf2[2 * 512 + 32 + 44], 0);
        assert_eq!(bin_to_uf2(&[1u8; 257], 0x1000_0000, UF2_FAMILY_RP2040).len(), 2 * 512);
    }
}
