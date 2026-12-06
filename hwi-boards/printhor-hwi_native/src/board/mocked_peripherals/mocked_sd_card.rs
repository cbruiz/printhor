use printhor_hwa_common as hwa;
use std::cell::RefCell;
use std::fs::File;
use std::io::{Read, Seek, SeekFrom};
use std::path::Path;
use hwa::traits::{AsyncSDBlockDevice, SDBlockDevice};
use embedded_sdmmc::{Block, BlockCount, BlockIdx};

#[allow(unused)]
#[derive(Debug, Clone)]
enum Error {
    #[allow(unused)]
    Filesystem(embedded_sdmmc::Error<embedded_sdmmc::SdCardError>),
    #[allow(unused)]
    Disk(embedded_sdmmc::SdCardError),
}

impl From<embedded_sdmmc::Error<embedded_sdmmc::SdCardError>> for Error {
    fn from(value: embedded_sdmmc::Error<embedded_sdmmc::SdCardError>) -> Error {
        Error::Filesystem(value)
    }
}

impl From<embedded_sdmmc::SdCardError> for Error {
    fn from(value: embedded_sdmmc::SdCardError) -> Error {
        Error::Disk(value)
    }
}

/// Whether the simulated card is taken out (see [sd_card_set_inserted])
static CARD_REMOVED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// Takes the simulated card out (`false`: every access fails, as with a real card pulled out) or
/// puts it back in (`true`), while the firmware runs
pub fn sd_card_set_inserted(inserted: bool) {
    CARD_REMOVED.store(!inserted, std::sync::atomic::Ordering::Relaxed);
}

pub struct MockedSDCardBlockDevice {
    /// None when the image could not be opened: the card behaves as not inserted
    file: RefCell<Option<File>>,
    /// Blocks written (copy on write): the image is never modified
    written: RefCell<std::collections::HashMap<u32, [u8; 512]>>,
    /// An access failed (see [AsyncSDBlockDevice::take_fault])
    fault: std::cell::Cell<bool>,
    /// The accesses are refused (see [AsyncSDBlockDevice::set_offline])
    offline: std::cell::Cell<bool>,
}

impl MockedSDCardBlockDevice {
    /// Never fails: a missing image is reported and then behaves as a card not inserted (every
    /// access fails), so the SD commands report errors instead of the firmware panicking
    pub fn new<P>(image_path: P) -> MockedSDCardBlockDevice
        where P: AsRef<Path>,
    {
        let file = match File::open(image_path) {
            Ok(f) => Some(f),
            Err(_e) => {
                hwa::error!("[sdcard] Unable to open the card image: {:?}. No card", _e);
                None
            }
        };
        MockedSDCardBlockDevice {
            file: RefCell::new(file),
            written: RefCell::new(Default::default()),
            fault: std::cell::Cell::new(false),
            offline: std::cell::Cell::new(false),
        }
    }

    fn no_card() -> std::io::Error {
        std::io::Error::new(std::io::ErrorKind::NotFound, "no card")
    }

    /// Fails when the card is taken out (see [sd_card_set_inserted]), and notes any failure. While
    /// offline, fails without accessing the card nor noting it
    fn checked<T>(&self, access: impl FnOnce() -> Result<T, std::io::Error>) -> Result<T, std::io::Error> {
        if self.offline.get() {
            return Err(std::io::Error::new(std::io::ErrorKind::NotConnected, "offline"));
        }
        let result = match CARD_REMOVED.load(std::sync::atomic::Ordering::Relaxed) {
            true => Err(Self::no_card()),
            false => access(),
        };
        if result.is_err() {
            self.fault.set(true);
        }
        result
    }
}

impl AsyncSDBlockDevice for MockedSDCardBlockDevice {
    type Lock = ();

    fn do_lock(&self) -> impl core::future::Future<Output = Option<()>> + use<> {
        core::future::ready(Some(()))
    }
    fn do_hold(&self, _lock: ()) -> Result<(), ()> {
        Ok(())
    }
    fn do_release(&self) -> Result<(), ()> {
        Ok(())
    }
    fn take_fault(&mut self) -> bool {
        self.fault.replace(false)
    }
    fn set_offline(&mut self, offline: bool) {
        self.offline.set(offline);
    }
}

impl SDBlockDevice for MockedSDCardBlockDevice {
    type Error = std::io::Error;

    fn read(
        &self,
        blocks: &mut [Block],
        start_block_idx: BlockIdx,
    ) -> Result<(), Self::Error> {
        self.checked(|| self.read_blocks(blocks, start_block_idx))
    }

    /// Kept in memory (copy on write): the card image of the repository is never modified
    fn write(&self, blocks: &[Block], start_block_idx: BlockIdx) -> Result<(), Self::Error> {
        self.checked(|| self.write_blocks(blocks, start_block_idx))
    }

    fn num_blocks(&self) -> Result<BlockCount, Self::Error> {
        self.checked(|| {
            let guard = self.file.borrow();
            let file = guard.as_ref().ok_or_else(Self::no_card)?;
            let num_blocks = file.metadata()?.len() / 512;
            Ok(BlockCount(num_blocks as u32))
        })
    }
}

impl MockedSDCardBlockDevice {
    fn read_blocks(&self, blocks: &mut [Block], start_block_idx: BlockIdx) -> Result<(), std::io::Error> {
        let mut guard = self.file.borrow_mut();
        let file = guard.as_mut().ok_or_else(Self::no_card)?;
        let written = self.written.borrow();
        for (i, block) in blocks.iter_mut().enumerate() {
            let idx = start_block_idx.0 + i as u32;
            match written.get(&idx) {
                Some(contents) => block.contents = *contents,
                None => {
                    file.seek(SeekFrom::Start(BlockIdx(idx).into_bytes()))?;
                    file.read_exact(&mut block.contents)?;
                }
            }
        }
        Ok(())
    }

    fn write_blocks(&self, blocks: &[Block], start_block_idx: BlockIdx) -> Result<(), std::io::Error> {
        if self.file.borrow().is_none() {
            return Err(Self::no_card());
        }
        let mut written = self.written.borrow_mut();
        for (i, block) in blocks.iter().enumerate() {
            written.insert(start_block_idx.0 + i as u32, block.contents);
        }
        Ok(())
    }
}
