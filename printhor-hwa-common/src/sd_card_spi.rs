//! Implementation borrowed and adapted from embedded_sdmmc to provide a pseudo-async approach

use crate as hwa;
use core::cell::RefCell;
#[cfg(feature = "with-sd-card")]
use embedded_hal_0::prelude::_embedded_hal_blocking_delay_DelayUs;
#[cfg(feature = "with-sd-card")]
use embedded_sdmmc::sdcard::spi::AcquireOpts;
#[cfg(feature = "with-sd-card")]
use embedded_sdmmc::{Block, BlockCount, BlockDevice, BlockIdx};

#[cfg(feature = "with-sd-card")]
use embedded_sdmmc::embedded_sdmmc_types::sdcard::{
    DATA_RES_ACCEPTED, DATA_RES_MASK, DATA_START_BLOCK, ERROR_OK, R1_IDLE_STATE,
    R1_ILLEGAL_COMMAND, R1_READY_STATE, STOP_TRAN_TOKEN, WRITE_MULTIPLE_TOKEN, crc7, crc16,
    csd::Csd,
};

/// Highest SPI clock allowed while the card is initialized (SD Physical Layer spec: 100-400 kHz
/// until the end of the identification). Many cards do not answer at all at a higher one.
#[cfg(feature = "with-sd-card")]
pub const SD_INIT_FREQUENCY: u32 = 400_000;
#[cfg(feature = "with-sd-card")]
use sd_cmd::*;

/// "Enter SPI mode" (CMD0) attempts before giving up with [Error::CardNotFound] (as SdFat's
/// `SD_CMD0_RETRY`). The card is initialized in a blocking way (the executor does not run
/// meanwhile), so without a card this must fail fast: each attempt waits for the response at most
/// [CMD0_RESPONSE_RETRIES] bytes and flushes 255 more, ~0.2 s in all at [SD_INIT_FREQUENCY].
/// It was `Delay::new_command()` attempts (10 000) of 10 000 response polls each: about an hour
/// without a card, so the boot never ended (the watchdog reset the board over and over)
const CMD0_ATTEMPTS: u32 = 10;

/// Response polls (one byte and 10 us each) of a CMD0. A card answers a command within NCR, at
/// most 8 bytes (SD Physical Layer spec); SdFat polls 255 bytes as well
const CMD0_RESPONSE_RETRIES: u32 = 0xFF;

/// SD command indices (SD Physical Layer spec). embedded-sdmmc >= 0.10 no longer exports them as
/// plain constants (it uses `CmdId`/`AcmdId`), so they are kept here with the same values.
#[allow(dead_code)]
mod sd_cmd {
    /// GO_IDLE_STATE - init card in spi mode if CS low
    pub const CMD0: u8 = 0x00;
    /// SEND_IF_COND - verify SD Memory Card interface operating condition
    pub const CMD8: u8 = 0x08;
    /// SEND_CSD - read the Card Specific Data (CSD register)
    pub const CMD9: u8 = 0x09;
    /// STOP_TRANSMISSION - end multiple block read sequence
    pub const CMD12: u8 = 0x0C;
    /// READ_SINGLE_BLOCK - read a single data block from the card
    pub const CMD17: u8 = 0x11;
    /// READ_MULTIPLE_BLOCK - read a multiple data blocks from the card
    pub const CMD18: u8 = 0x12;
    /// SEND_STATUS - read the card status register
    pub const CMD13: u8 = 0x0D;
    /// WRITE_BLOCK - write a single data block to the card
    pub const CMD24: u8 = 0x18;
    /// WRITE_MULTIPLE_BLOCK - write blocks of data until a STOP_TRANSMISSION
    pub const CMD25: u8 = 0x19;
    /// SET_WR_BLK_ERASE_COUNT - number of blocks to pre-erase before a multiple block write
    pub const ACMD23: u8 = 0x17;
    /// APP_CMD - escape for application specific command
    pub const CMD55: u8 = 0x37;
    /// READ_OCR - read the OCR register of a card
    pub const CMD58: u8 = 0x3A;
    /// CRC_ON_OFF - enable or disable CRC checking
    pub const CMD59: u8 = 0x3B;
    /// SD_SEND_OP_COMD - Sends host capacity support information and activates the card's
    /// initialization process
    pub const ACMD41: u8 = 0x29;
}

/// A board function that sets the clock (Hz) of the SPI bus (see [SPIAdapter::with_frequency_control])
pub type SpiFrequencySetter<H> = fn(&mut <H as hwa::AsyncMutexStrategy>::Resource, u32);

/// Adapter to manage multiple drivers
pub struct SPIAdapter<H, PIN>
where
    H: hwa::AsyncMutexStrategy + 'static,
    <H as hwa::AsyncMutexStrategy>::Resource: embedded_hal_0::blocking::spi::Transfer<u8>,
    <H as hwa::AsyncMutexStrategy>::Resource: embedded_hal_0::blocking::spi::Write<u8>,
    PIN: embedded_hal_0::digital::v2::OutputPin,
{
    spi: hwa::StaticAsyncController<H>,
    cs: RefCell<PIN>,
    card_type: RefCell<Option<CardType>>,
    /// An access failed (see [hwa::traits::AsyncSDBlockDevice::take_fault])
    fault: core::cell::Cell<bool>,
    /// The accesses are refused (see [hwa::traits::AsyncSDBlockDevice::set_offline])
    offline: core::cell::Cell<bool>,
    options: AcquireOpts,
    /// Sets the SPI clock (Hz) of the bus, and the clock to use once the card is initialized (see
    /// [Self::with_frequency_control])
    frequency: Option<(SpiFrequencySetter<H>, u32)>,
}

impl<H, PIN> SPIAdapter<H, PIN>
where
    H: hwa::AsyncMutexStrategy + 'static,
    <H as hwa::AsyncMutexStrategy>::Resource: embedded_hal_0::blocking::spi::Transfer<u8>,
    <H as hwa::AsyncMutexStrategy>::Resource: embedded_hal_0::blocking::spi::Write<u8>,
    PIN: embedded_hal_0::digital::v2::OutputPin,
{
    pub fn new(spi: hwa::StaticAsyncController<H>, cs: PIN) -> Self {
        Self {
            spi,
            cs: RefCell::new(cs),
            card_type: RefCell::new(None),
            fault: core::cell::Cell::new(false),
            offline: core::cell::Cell::new(false),
            options: AcquireOpts::default(),
            frequency: None,
        }
    }

    /// The card is initialized at [SD_INIT_FREQUENCY] and then used at `frequency`: `set` changes
    /// the clock of the SPI bus (a board function, e.g. `Spi::set_config`). Without it the card is
    /// initialized at the clock the bus was configured with, which many cards do not accept.
    pub fn with_frequency_control(mut self, set: SpiFrequencySetter<H>, frequency: u32) -> Self {
        self.frequency = Some((set, frequency));
        self
    }

    fn set_frequency(&self, hz: u32) {
        if let Some((set, _)) = self.frequency {
            let _ = self.spi.apply_or_error(
                |spi| {
                    set(spi, hz);
                    Ok(())
                },
                (),
            );
        }
    }

    pub async fn retain(&self) {
        let _ = self.spi.retain().await;
    }

    pub fn release(&self) {
        let _ = self.spi.release();
    }

    /// Read the 'card specific data' block.
    fn read_csd(&self) -> Result<Csd, Error> {
        if self.card_type.borrow().is_none() {
            return Err(Error::CardNotFound);
        }
        if self.card_command(CMD9, 0)? != 0 {
            return Err(Error::RegisterReadError);
        }
        // The CSD layout is selected from its CSD_STRUCTURE field (as embedded-sdmmc 0.10 does)
        let mut csd_raw = [0u8; 16];
        self.read_data(&mut csd_raw)?;
        Csd::new(&csd_raw).map_err(|_| Error::RegisterReadError)
    }

    /// Read an arbitrary number of bytes from the card using the SD Card
    /// protocol and an optional CRC. Always fills the given buffer, so make
    /// sure it's the right size.
    fn read_data(&self, buffer: &mut [u8]) -> Result<(), Error> {
        // Get first non-FF byte.
        let mut delay = Delay::new_read();
        let status = loop {
            let s = self.read_byte()?;
            if s != 0xFF {
                break s;
            }
            delay.delay(Error::TimeoutReadBuffer)?;
        };
        if status != DATA_START_BLOCK {
            return Err(Error::ReadError);
        }

        for b in buffer.iter_mut() {
            *b = 0xFF;
        }
        self.transfer_bytes(buffer)?;

        // These two bytes are always sent. They are either a valid CRC, or
        // junk, depending on whether CRC mode was enabled.
        let mut crc_bytes = [0xFF; 2];
        self.transfer_bytes(&mut crc_bytes)?;
        if self.options.use_crc {
            let crc = u16::from_be_bytes(crc_bytes);
            let calc_crc = crc16(buffer);
            if crc != calc_crc {
                return Err(Error::CrcError(crc, calc_crc));
            }
        }

        Ok(())
    }

    fn cs_high(&self) -> Result<(), Error> {
        self.cs
            .borrow_mut()
            .set_high()
            .map_err(|_| Error::GpioError)
    }

    fn cs_low(&self) -> Result<(), Error> {
        self.cs.borrow_mut().set_low().map_err(|_| Error::GpioError)
    }

    /// The address of a block for the card (bytes for SD1/SD2, blocks for SDHC), identifying it
    /// first when it is not yet
    fn start_index(&self, block: BlockIdx) -> Result<u32, Error> {
        self.check_init()?;
        match *self.card_type.borrow() {
            Some(CardType::SD1 | CardType::SD2) => Ok(block.0 * 512),
            Some(CardType::SDHC) => Ok(block.0),
            None => Err(Error::CardNotFound),
        }
    }

    /// Check the card is initialised.
    fn check_init(&self) -> Result<(), Error> {
        if self.card_type.borrow().is_none() {
            // If we don't know what the card type is, try and initialise the
            // card. This will tell us what type of card it is.
            self.acquire()
        } else {
            Ok(())
        }
    }

    fn acquire(&self) -> Result<(), Error> {
        hwa::debug!("CSCARD_SPI: Acquiring");
        let f = |s: &Self| {
            // Assume it hasn't worked
            let mut card_type;
            hwa::debug!("CSCARD_SPI: Reset card..");
            // Supply minimum of 74 clock cycles without CS asserted.
            s.cs_high()?;
            s.write_bytes(&[0xFF; 10])?;
            // Assert CS
            s.cs_low()?;
            // Enter SPI mode. Bounded by CMD0_ATTEMPTS: this is what fails without a card
            let mut delay = Delay::new(CMD0_ATTEMPTS);
            for _attempts in 1.. {
                hwa::debug!("Enter SPI mode, attempt: {}..", _attempts);
                match s.card_command(CMD0, 0) {
                    Err(Error::TimeoutCommand(0)) => {
                        hwa::debug!("\tEnter SPI mode, timeout");
                        // Try again?
                        //warn!("Timed out, trying again...");
                        // Try flushing the card as done here: https://github.com/greiman/SdFat/blob/master/src/SdCard/SdSpiCard.cpp#L170,
                        // https://github.com/rust-embedded-community/embedded-sdmmc-rs/pull/65#issuecomment-1270709448
                        for _ in 0..0xFF {
                            s.write_byte(0xFF)?;
                        }
                    }
                    Err(e) => {
                        hwa::debug!("\tEnter SPI mode: ERROR");
                        return Err(e);
                    }
                    Ok(R1_IDLE_STATE) => {
                        hwa::debug!("\tEnter SPI mode: IDLE");
                        break;
                    }
                    Ok(_r) => {
                        // Try again
                        hwa::debug!("\tEnter SPI mode, got response {:x}. Trying again", _r);
                        //warn!("Got response: {:x}, trying again..", _r);
                    }
                }

                delay.delay(Error::CardNotFound)?;
            }
            // Enable CRC
            //debug!("Enable CRC: {}", s.options.use_crc);
            // "The SPI interface is initialized in the CRC OFF mode in default"
            // -- SD Part 1 Physical Layer Specification v9.00, Section 7.2.2 Bus Transfer Protection
            if s.options.use_crc && s.card_command(CMD59, 1)? != R1_IDLE_STATE {
                return Err(Error::CantEnableCRC);
            }
            // Check card version
            let mut delay = Delay::new_command();
            let arg = loop {
                if s.card_command(CMD8, 0x1AA)? == (R1_ILLEGAL_COMMAND | R1_IDLE_STATE) {
                    card_type = CardType::SD1;
                    break 0;
                }
                let mut buffer = [0xFF; 4];
                s.transfer_bytes(&mut buffer)?;
                let status = buffer[3];
                if status == 0xAA {
                    card_type = CardType::SD2;
                    break 0x4000_0000;
                }
                delay.delay(Error::TimeoutCommand(CMD8))?;
            };

            let mut delay = Delay::new_command();
            while s.card_acmd(ACMD41, arg)? != R1_READY_STATE {
                delay.delay(Error::TimeoutACommand(ACMD41))?;
            }

            if card_type == CardType::SD2 {
                if s.card_command(CMD58, 0)? != 0 {
                    return Err(Error::Cmd58Error);
                }
                let mut buffer = [0xFF; 4];
                s.transfer_bytes(&mut buffer)?;
                if (buffer[0] & 0xC0) == 0xC0 {
                    card_type = CardType::SDHC;
                }
                // Ignore the other three bytes
            }
            hwa::debug!("Card type: {:?}", card_type);
            s.card_type.borrow_mut().replace(card_type);
            Ok(())
        };
        // The identification runs at the low clock; the bus goes back to its working clock
        // whatever the result (it is shared)
        self.set_frequency(SD_INIT_FREQUENCY);
        let result = f(self);
        let cs = self.cs_high();
        let _ = self.read_byte();
        if let Some((_, hz)) = self.frequency {
            self.set_frequency(hz);
        }
        cs?;
        result
    }

    /// Write an arbitrary number of bytes to the card using the SD protocol and an optional CRC
    fn write_data(&self, token: u8, buffer: &[u8]) -> Result<(), Error> {
        self.write_byte(token)?;
        self.write_bytes(buffer)?;
        let crc_bytes = if self.options.use_crc {
            crc16(buffer).to_be_bytes()
        } else {
            [0xFF, 0xFF]
        };
        // These two bytes are always sent. They are either a valid CRC, or junk, depending on
        // whether CRC mode was enabled.
        self.write_bytes(&crc_bytes)?;
        let status = self.read_byte()?;
        if (status & DATA_RES_MASK) != DATA_RES_ACCEPTED {
            Err(Error::WriteError)
        } else {
            Ok(())
        }
    }

    /// Perform a function that might error with the chipselect low.
    /// Always releases the chipselect, even if the function errors.
    fn with_chip_select<F, T>(&self, func: F) -> Result<T, Error>
    where
        F: FnOnce(&Self) -> Result<T, Error>,
    {
        self.cs_low()?;
        let result = func(self);
        self.cs_high()?;
        result
    }
    fn card_acmd(&self, command: u8, arg: u32) -> Result<u8, Error> {
        self.card_command(CMD55, 0)?;
        self.card_command(command, arg)
    }

    /// Perform a command.
    fn card_command(&self, command: u8, arg: u32) -> Result<u8, Error> {
        if command != CMD0 && command != CMD12 {
            self.wait_not_busy(Delay::new_command())?;
        }

        let mut buf = [
            0x40 | command,
            (arg >> 24) as u8,
            (arg >> 16) as u8,
            (arg >> 8) as u8,
            arg as u8,
            0,
        ];
        // embedded-sdmmc >= 0.10 returns the raw 7-bit CRC: the byte is the CRC and the end bit
        // (0.8 returned that byte). With the raw CRC every command but CMD0 (still in SD mode
        // only for some cards) is rejected with a CRC error, e.g. CMD8: the card never opened
        buf[5] = (crc7(&buf[0..5]) << 1) | 1;

        self.write_bytes(&buf)?;

        // skip stuff byte for stop read
        if command == CMD12 {
            let _result = self.read_byte()?;
        }

        // CMD0 probes for the card: without one nothing ever answers, so it is not waited for as
        // long as the other commands (see CMD0_ATTEMPTS)
        let mut delay = if command == CMD0 {
            Delay::new(CMD0_RESPONSE_RETRIES)
        } else {
            Delay::new_command()
        };
        loop {
            let result = self.read_byte()?;
            if (result & 0x80) == ERROR_OK {
                return Ok(result);
            }
            delay.delay(Error::TimeoutCommand(command))?;
        }
    }

    /// Receive a byte from the SPI bus by clocking out an 0xFF byte.
    fn read_byte(&self) -> Result<u8, Error> {
        self.transfer_byte(0xFF)
    }

    /// Send a byte over the SPI bus and ignore what comes back.
    fn write_byte(&self, out: u8) -> Result<(), Error> {
        let _ = self.transfer_byte(out)?;
        Ok(())
    }

    /// Send one byte and receive one byte over the SPI bus.
    fn transfer_byte(&self, out: u8) -> Result<u8, Error> {
        let mut in_out: [u8; 1] = [out];
        let _result = self.spi.apply_or_error(
            |spi| {
                use embedded_hal_0::blocking::spi::Transfer;
                spi.transfer(&mut in_out).map_err(|_| Error::Transport)
            },
            Error::Transport,
        )?;
        Ok(in_out[0])
    }

    /// Send mutiple bytes and ignore what comes back over the SPI bus.
    fn write_bytes(&self, out: &[u8]) -> Result<(), Error> {
        self.spi.apply_or_error(
            |spi| {
                use embedded_hal_0::blocking::spi::Write;
                spi.write(out).map_err(|_e| Error::Transport)
            },
            Error::Transport,
        )
    }

    /// Send multiple bytes and replace them with what comes back over the SPI bus.
    fn transfer_bytes<'a>(&self, in_out: &'a mut [u8]) -> Result<&'a [u8], Error> {
        self.spi.apply_or_error(
            move |spi| {
                use embedded_hal_0::blocking::spi::Transfer;
                spi.transfer(in_out).map_err(|_e| Error::Transport)
            },
            Error::Transport,
        )
    }

    /// Refuses the access while offline (see [hwa::traits::AsyncSDBlockDevice::set_offline]):
    /// before touching the bus, and not noted as a fault
    fn online(&self) -> Result<(), Error> {
        match self.offline.get() {
            true => Err(Error::CardNotFound),
            false => Ok(()),
        }
    }

    /// Notes a failed access: the card may have been taken out or replaced, so it is identified
    /// again on the next access (a new card starts in SD mode: it ignores the commands until CMD0),
    /// and the volume opened on it becomes stale (see [hwa::traits::AsyncSDBlockDevice::take_fault])
    #[inline(never)]
    fn checked<T>(&self, result: Result<T, Error>) -> Result<T, Error> {
        if result.is_err() {
            self.fault.set(true);
            self.card_type.replace(None);
        }
        result
    }

    /// Spin until the card returns 0xFF, or we spin too many times and
    /// timeout.
    fn wait_not_busy(&self, mut delay: Delay) -> Result<(), Error> {
        //crate::info!("wait_not_busy()");
        loop {
            let s = self.read_byte()?;
            if s == 0xFF {
                break;
            }
            delay.delay(Error::TimeoutWaitNotBusy)?;
        }
        Ok(())
    }
}

impl<H, PIN> BlockDevice for SPIAdapter<H, PIN>
where
    H: hwa::AsyncMutexStrategy,
    <H as hwa::AsyncMutexStrategy>::Resource: embedded_hal_0::blocking::spi::Transfer<u8>,
    <H as hwa::AsyncMutexStrategy>::Resource: embedded_hal_0::blocking::spi::Write<u8>,
    PIN: embedded_hal_0::digital::v2::OutputPin,
{
    type Error = Error;

    fn read(
        &self,
        blocks: &mut [Block],
        start_block_idx: BlockIdx,
    ) -> Result<(), Self::Error> {
        self.online()?;
        let start_idx = self.checked(self.start_index(start_block_idx))?;
        let result = self.with_chip_select(|s| {
            if blocks.len() == 1 {
                // Start a single-block read
                s.card_command(CMD17, start_idx)?;
                s.read_data(&mut blocks[0].contents)?;
            } else {
                // Start a multi-block read
                s.card_command(CMD18, start_idx)?;
                for block in blocks.iter_mut() {
                    s.read_data(&mut block.contents)?;
                }
                // Stop the read
                s.card_command(CMD12, 0)?;
            }
            Ok(())
        });
        self.checked(result)
    }

    /// Writes the blocks (as embedded-sdmmc's `SdCard`): CMD24 for one block, ACMD23 + CMD25
    /// for several
    fn write(&self, blocks: &[Block], start_block_idx: BlockIdx) -> Result<(), Self::Error> {
        self.online()?;
        let start_idx = self.checked(self.start_index(start_block_idx))?;
        let result = self.with_chip_select(|s| {
            if blocks.len() == 1 {
                s.card_command(CMD24, start_idx)?;
                s.write_data(DATA_START_BLOCK, &blocks[0].contents)?;
                s.wait_not_busy(Delay::new_write())?;
                if s.card_command(CMD13, 0)? != 0x00 {
                    return Err(Error::WriteError);
                }
                if s.read_byte()? != 0x00 {
                    return Err(Error::WriteError);
                }
            } else {
                // Pre-erase (faster multiple block writes on some cards)
                s.card_acmd(ACMD23, blocks.len() as u32)?;
                s.wait_not_busy(Delay::new_write())?;
                s.card_command(CMD25, start_idx)?;
                for block in blocks.iter() {
                    s.wait_not_busy(Delay::new_write())?;
                    s.write_data(WRITE_MULTIPLE_TOKEN, &block.contents)?;
                }
                s.wait_not_busy(Delay::new_write())?;
                s.write_byte(STOP_TRAN_TOKEN)?;
            }
            Ok(())
        });
        self.checked(result)
    }

    fn num_blocks(&self) -> Result<BlockCount, Self::Error> {
        self.online()?;
        let num_blocks = self.checked(self.with_chip_select(|s| {
            let csd = s.read_csd()?;
            //debug!("CSD: {:?}", csd);
            Ok(csd.card_capacity_blocks())
        }))?;
        Ok(BlockCount(num_blocks))
    }
}

impl<H, PIN> hwa::traits::AsyncSDBlockDevice for SPIAdapter<H, PIN>
where
    H: hwa::AsyncMutexStrategy,
    <H as hwa::AsyncMutexStrategy>::Resource: embedded_hal_0::blocking::spi::Transfer<u8>,
    <H as hwa::AsyncMutexStrategy>::Resource: embedded_hal_0::blocking::spi::Write<u8>,
    PIN: embedded_hal_0::digital::v2::OutputPin,
{
    type Lock = hwa::AsyncMutexGuard<
        'static,
        <H as hwa::AsyncMutexStrategy>::AsyncMutexType,
        <H as hwa::AsyncMutexStrategy>::Resource,
    >;

    /// Locks the SPI bus (its static mutex) without borrowing `self`. It used to retain a clone
    /// of the controller, whose own holder dropped the guard right away: `self.spi` was never
    /// retained and every transfer failed with [Error::Transport] (the volume never opened)
    fn do_lock(&self) -> impl core::future::Future<Output = Option<Self::Lock>> + use<H, PIN> {
        self.spi.lock_owned()
    }

    fn do_hold(&self, lock: Self::Lock) -> Result<(), ()> {
        self.spi.hold(lock)
    }

    fn do_release(&self) -> Result<(), ()> {
        self.release();
        Ok(())
    }

    fn reset_card(&mut self) {
        self.card_type.replace(None);
    }

    fn take_fault(&mut self) -> bool {
        self.fault.replace(false)
    }

    fn set_offline(&mut self, offline: bool) {
        self.offline.set(offline);
    }
}

#[cfg_attr(feature = "with-defmt", derive(defmt::Format))]
#[derive(Debug, Copy, Clone)]
pub enum Error {
    /// We got an error from the SPI peripheral
    Transport,
    /// We failed to enable CRC checking on the SD card
    CantEnableCRC,
    /// We didn't get a response when reading data from the card
    TimeoutReadBuffer,
    /// We didn't get a response when waiting for the card to not be busy
    TimeoutWaitNotBusy,
    /// We didn't get a response when executing this command
    TimeoutCommand(u8),
    /// We didn't get a response when executing this application-specific command
    TimeoutACommand(u8),
    /// We got a bad response from Command 58
    Cmd58Error,
    /// We failed to read the Card Specific Data register
    RegisterReadError,
    /// We got a CRC mismatch (card gave us, we calculated)
    CrcError(u16, u16),
    /// Error reading from the card
    ReadError,

    /// Error writing to the card (rejected data block or bad status after the write)
    WriteError,

    /// Can't perform this operation with the card in this state
    #[allow(unused)]
    BadState,

    /// Couldn't find the card
    CardNotFound,
    /// Couldn't set a GPIO pin
    GpioError,
}

/// As the derived `Debug` (`TimeoutCommand(8)`, `CrcError(1, 2)`), written by hand: the derived
/// one takes the generic tuple formatting (~0.9 KB on the Cortex-M0+), and this text is what M21
/// and M20 report when the card can not be opened
impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let (name, args): (&str, [Option<u16>; 2]) = match *self {
            Error::Transport => ("Transport", [None, None]),
            Error::CantEnableCRC => ("CantEnableCRC", [None, None]),
            Error::TimeoutReadBuffer => ("TimeoutReadBuffer", [None, None]),
            Error::TimeoutWaitNotBusy => ("TimeoutWaitNotBusy", [None, None]),
            Error::TimeoutCommand(c) => ("TimeoutCommand", [Some(c.into()), None]),
            Error::TimeoutACommand(c) => ("TimeoutACommand", [Some(c.into()), None]),
            Error::Cmd58Error => ("Cmd58Error", [None, None]),
            Error::RegisterReadError => ("RegisterReadError", [None, None]),
            Error::CrcError(a, b) => ("CrcError", [Some(a), Some(b)]),
            Error::ReadError => ("ReadError", [None, None]),
            Error::WriteError => ("WriteError", [None, None]),
            Error::BadState => ("BadState", [None, None]),
            Error::CardNotFound => ("CardNotFound", [None, None]),
            Error::GpioError => ("GpioError", [None, None]),
        };
        f.write_str(name)?;
        let mut separator = "(";
        for value in args.into_iter().flatten() {
            f.write_str(separator)?;
            core::fmt::Display::fmt(&value, f)?;
            separator = ", ";
        }
        if separator != "(" {
            f.write_str(")")?;
        }
        Ok(())
    }
}

impl core::error::Error for Error {}

#[cfg_attr(feature = "with-defmt", derive(defmt::Format))]
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum CardType {
    /// A standard-capacity SD Card supporting v1.x of the standard.
    ///
    /// Uses byte-addressing internally, so limited to 2GiB in size.
    SD1,
    /// A standard-capacity SD Card supporting v2.x of the standard.
    ///
    /// Uses byte-addressing internally, so limited to 2GiB in size.
    SD2,
    /// A high-capacity 'SDHC' Card.
    ///
    /// Uses block-addressing internally to support capacities above 2GiB.
    SDHC,
}

/// This an object you can use to busy-wait with a timeout.
///
/// Will let you call `delay` up to `max_retries` times before `delay` returns
/// an error.
struct Delay {
    retries_left: u32,
}

impl Delay {
    /// The default number of retries for a read operation.
    ///
    /// At ~10us each this is ~100ms.
    ///
    /// See `Part1_Physical_Layer_Simplified_Specification_Ver9.00-1.pdf` Section 4.6.2.1
    pub const DEFAULT_READ_RETRIES: u32 = 10_000;

    /// The default number of retries for a write operation.
    ///
    /// At ~10us each this is ~500ms.
    ///
    /// See `Part1_Physical_Layer_Simplified_Specification_Ver9.00-1.pdf` Section 4.6.2.2
    pub const DEFAULT_WRITE_RETRIES: u32 = 50_000;

    /// The default number of retries for a control command.
    ///
    /// At ~10us each this is ~100ms.
    ///
    /// No value is given in the specification, so we pick the same as the read timeout.
    pub const DEFAULT_COMMAND_RETRIES: u32 = 10_000;

    /// Create a new Delay object with the given maximum number of retries.
    fn new(max_retries: u32) -> Delay {
        Delay {
            retries_left: max_retries,
        }
    }

    /// Create a new Delay object with the maximum number of retries for a read operation.
    fn new_read() -> Delay {
        Delay::new(Self::DEFAULT_READ_RETRIES)
    }

    /// Create a new Delay object with the maximum number of retries for a write operation.
    fn new_write() -> Delay {
        Delay::new(Self::DEFAULT_WRITE_RETRIES)
    }

    /// Create a new Delay object with the maximum number of retries for a command operation.
    fn new_command() -> Delay {
        Delay::new(Self::DEFAULT_COMMAND_RETRIES)
    }

    /// Wait for a while.
    ///
    /// Checks the retry counter first, and if we hit the max retry limit, the
    /// value `err` is returned. Otherwise, we wait for 10us and then return
    /// `Ok(())`.
    fn delay(&mut self, err: Error) -> Result<(), Error> {
        if self.retries_left == 0 {
            Err(err)
        } else {
            //block_on(embassy_time::Timer::after(Duration::from_micros(10)));

            let mut delay = embassy_time::Delay;
            delay.delay_us(10u8);
            self.retries_left -= 1;
            Ok(())
        }
    }
}

#[cfg(all(test, feature = "with-sd-card"))]
mod no_card_tests {
    use super::*;
    use hwa::traits::AsyncSDBlockDevice;
    use std::sync::atomic::{AtomicUsize, Ordering};

    /// Bytes clocked over the bus by [NoCardSpi]
    static CLOCKED_BYTES: AtomicUsize = AtomicUsize::new(0);

    /// An SPI bus with no card: MISO stays high (pull-up), every byte read is 0xFF
    struct NoCardSpi;

    impl embedded_hal_0::blocking::spi::Transfer<u8> for NoCardSpi {
        type Error = ();
        fn transfer<'w>(&mut self, words: &'w mut [u8]) -> Result<&'w [u8], ()> {
            CLOCKED_BYTES.fetch_add(words.len(), Ordering::Relaxed);
            words.fill(0xFF);
            Ok(words)
        }
    }

    impl embedded_hal_0::blocking::spi::Write<u8> for NoCardSpi {
        type Error = ();
        fn write(&mut self, words: &[u8]) -> Result<(), ()> {
            CLOCKED_BYTES.fetch_add(words.len(), Ordering::Relaxed);
            Ok(())
        }
    }

    struct CsPin;

    impl embedded_hal_0::digital::v2::OutputPin for CsPin {
        type Error = ();
        fn set_low(&mut self) -> Result<(), ()> {
            Ok(())
        }
        fn set_high(&mut self) -> Result<(), ()> {
            Ok(())
        }
    }

    /// Without a card the initialization must give up fast: it blocks the executor, and the
    /// boot mounts the card (MKS Robin Nano: the board never booted without a card, the watchdog
    /// reset it in the middle of an ~1 h CMD0 retry loop)
    #[futures_test::test]
    async fn acquire_without_card_gives_up_fast() {
        type SpiStrategy = hwa::AsyncHoldableStrategy<hwa::AsyncNoopMutexType, NoCardSpi>;
        let spi = hwa::make_static_async_controller!("NoCardSpi", SpiStrategy, NoCardSpi);
        let adapter = SPIAdapter::new(spi, CsPin);
        let lock = adapter.do_lock().await.expect("the bus is free");
        adapter.do_hold(lock).expect("the bus is held");

        let started = std::time::Instant::now();
        assert!(matches!(adapter.acquire(), Err(Error::CardNotFound)));

        // 10 wake-up bytes, then each CMD0 attempt: 6 bytes of command, the response polls and
        // 255 bytes of flush; and 1 byte after the deselect. `Delay::new(n)` lets n retries:
        // n + 1 attempts / polls
        let per_attempt = 6 + (CMD0_RESPONSE_RETRIES as usize + 1) + 0xFF;
        let expected = 10 + (CMD0_ATTEMPTS as usize + 1) * per_attempt + 1;
        assert_eq!(CLOCKED_BYTES.load(Ordering::Relaxed), expected);
        // ~20 us per byte at SD_INIT_FREQUENCY on the board: well below a second
        assert!(expected * 20 < 250_000, "{} bytes take too long at 400 kHz", expected);
        // Here only the 10 us delays of the polls count
        assert!(started.elapsed() < std::time::Duration::from_secs(1));
    }
}

#[cfg(all(test, feature = "with-sd-card"))]
mod display_tests {
    use super::Error;

    /// The text of the errors is the one of the derived `Debug`
    #[test]
    fn display_is_debug() {
        for e in [
            Error::Transport,
            Error::CantEnableCRC,
            Error::TimeoutReadBuffer,
            Error::TimeoutWaitNotBusy,
            Error::TimeoutCommand(8),
            Error::TimeoutACommand(41),
            Error::Cmd58Error,
            Error::RegisterReadError,
            Error::CrcError(0x1234, 7),
            Error::ReadError,
            Error::WriteError,
            Error::BadState,
            Error::CardNotFound,
            Error::GpioError,
        ] {
            assert_eq!(std::format!("{}", e), std::format!("{:?}", e));
        }
    }
}

/// The adapter against an emulated card ([Card]): the SPI side of an SD card (SD Physical Layer
/// spec, SPI mode) byte by byte as the bus clocks them. Its identification (SD1, SD2, SDHC), the
/// addressing of each kind (bytes, blocks), the reads and writes of one and several blocks, the
/// capacity (CSD v1 and v2), and the faults: a CRC error, a block rejected, no data, offline
#[cfg(all(test, feature = "with-sd-card"))]
mod card_tests {
    use super::*;
    use embedded_sdmmc::embedded_sdmmc_types::sdcard::DATA_START_BLOCK;
    use hwa::traits::AsyncSDBlockDevice;
    use std::collections::{BTreeMap, VecDeque};
    use std::sync::{Arc, Mutex};
    use std::vec::Vec;

    /// The working clock of the bus (Hz)
    const WORKING_CLOCK: u32 = 12_000_000;
    /// CMD25's data token, and the token that ends the write
    const WRITE_MULTIPLE: u8 = 0xFC;
    const STOP_TRANSMISSION: u8 = 0xFD;

    /// What the card reads from the bus
    #[derive(Clone, Copy, PartialEq, Debug)]
    enum Receive {
        /// Commands (0xFF between them: the bus idle)
        Command,
        /// The token of a block written (CMD24: 0xFE; CMD25: 0xFC, or 0xFD that ends it) at block `at`
        Token { multiple: bool, at: u32 },
        /// The bytes of the block written (and its CRC)
        Data { multiple: bool, at: u32 },
    }

    /// The faults the card shows
    #[derive(Default, Clone, Copy)]
    struct Faults {
        /// The CRC sent with the blocks read is wrong
        bad_read_crc: bool,
        /// The blocks written are rejected (data response: CRC error)
        reject_writes: bool,
        /// No data after a read command
        no_data: bool,
    }

    struct Card {
        kind: CardType,
        /// The capacity it reports (CSD v1 for SD1 and SD2, v2 for SDHC), in blocks
        capacity: u32,
        /// ACMD41 answers "idle" this many times before "ready"
        busy_inits: u32,
        /// The blocks written; the others hold [Card::pattern]
        blocks: BTreeMap<u32, [u8; 512]>,
        selected: bool,
        crc_on: bool,
        /// After CMD55: the next command is an application one
        app: bool,
        receive: Receive,
        cmd: Vec<u8>,
        data: Vec<u8>,
        out: VecDeque<u8>,
        /// CMD18: the next block streamed
        streaming: Option<u32>,
        /// The commands received (`ACMD`s as 0x80 | index) with their argument
        log: Vec<(u8, u32)>,
        /// Commands with a wrong CRC7
        crc_errors: u32,
        /// Bytes clocked
        clocked: usize,
        /// The clocks the bus was set to (see [SPIAdapter::with_frequency_control])
        clocks: Vec<u32>,
        faults: Faults,
    }

    impl Card {
        fn new(kind: CardType) -> Arc<Mutex<Card>> {
            let capacity = match kind {
                CardType::SDHC => 8 * 1024,
                _ => 1024 << 9,
            };
            Arc::new(Mutex::new(Card {
                kind,
                capacity,
                busy_inits: 3,
                blocks: BTreeMap::new(),
                selected: false,
                crc_on: false,
                app: false,
                receive: Receive::Command,
                cmd: Vec::new(),
                data: Vec::new(),
                out: VecDeque::new(),
                streaming: None,
                log: Vec::new(),
                crc_errors: 0,
                clocked: 0,
                clocks: Vec::new(),
                faults: Faults::default(),
            }))
        }

        /// The content of a block never written
        fn pattern(block: u32) -> [u8; 512] {
            core::array::from_fn(|k| (block as usize * 7 + k * 3) as u8)
        }

        fn block(&self, block: u32) -> [u8; 512] {
            self.blocks.get(&block).copied().unwrap_or_else(|| Self::pattern(block))
        }

        /// The block addressed by a command: in bytes on the standard capacity cards
        fn address(&self, arg: u32) -> u32 {
            match self.kind {
                CardType::SDHC => arg,
                _ => {
                    assert_eq!(arg % 512, 0, "a byte address not at a block");
                    arg / 512
                }
            }
        }

        /// The CSD register (with its CRC7): v2 for SDHC (C_SIZE), v1 for the others (C_SIZE,
        /// C_SIZE_MULT, READ_BL_LEN)
        fn csd(&self) -> [u8; 16] {
            let mut raw = [0u8; 16];
            let mut set = |lo: u32, hi: u32, value: u64| {
                for bit in lo..=hi {
                    if value >> (bit - lo) & 1 != 0 {
                        raw[15 - (bit / 8) as usize] |= 1 << (bit % 8);
                    }
                }
            };
            set(80, 83, 9);
            match self.kind {
                CardType::SDHC => {
                    set(126, 127, 1);
                    set(48, 69, u64::from(self.capacity / 1024 - 1));
                }
                _ => {
                    // (C_SIZE + 1) << (C_SIZE_MULT + READ_BL_LEN - 7) blocks
                    set(62, 73, 1023);
                    set(47, 49, 7);
                }
            }
            raw[15] = (crc7(&raw[..15]) << 1) | 1;
            raw
        }

        /// A data block as the card sends it: a byte of wait, its token, the data and its CRC
        fn send_data(&mut self, data: &[u8]) {
            let mut crc = crc16(data);
            if self.faults.bad_read_crc {
                crc ^= 0x5A5A;
            }
            self.out.extend([0xFF, DATA_START_BLOCK]);
            self.out.extend(data.iter().copied());
            self.out.extend(crc.to_be_bytes());
        }

        /// An R1 response, after a byte of wait (NCR)
        fn respond(&mut self, r1: u8) {
            self.out.extend([0xFF, r1]);
        }

        fn command(&mut self) {
            let cmd = core::mem::take(&mut self.cmd);
            let index = cmd[0] & 0x3F;
            let arg = u32::from_be_bytes([cmd[1], cmd[2], cmd[3], cmd[4]]);
            if cmd[5] != (crc7(&cmd[..5]) << 1) | 1 {
                self.crc_errors += 1;
            }
            let app = core::mem::take(&mut self.app);
            self.log.push((index | if app { 0x80 } else { 0 }, arg));
            let idle = match self.busy_inits {
                0 => R1_READY_STATE,
                _ => R1_IDLE_STATE,
            };
            match (app, index) {
                (_, CMD0) => {
                    self.busy_inits = 3;
                    self.crc_on = false;
                    self.streaming = None;
                    self.receive = Receive::Command;
                    self.respond(R1_IDLE_STATE);
                }
                (_, CMD59) => {
                    self.crc_on = arg & 1 != 0;
                    self.respond(idle);
                }
                (_, CMD8) => match self.kind {
                    CardType::SD1 => self.respond(R1_ILLEGAL_COMMAND | R1_IDLE_STATE),
                    _ => {
                        self.respond(idle);
                        self.out.extend([0x00, 0x00, (arg >> 8) as u8 & 0x0F, arg as u8]);
                    }
                },
                (_, CMD55) => {
                    self.app = true;
                    self.respond(idle);
                }
                (true, ACMD41) => {
                    self.busy_inits = self.busy_inits.saturating_sub(1);
                    let r1 = match self.busy_inits {
                        0 => R1_READY_STATE,
                        _ => R1_IDLE_STATE,
                    };
                    self.respond(r1);
                }
                (true, ACMD23) => self.respond(R1_READY_STATE),
                (_, CMD58) => {
                    self.respond(R1_READY_STATE);
                    // Powered up; CCS (block addressing) on SDHC
                    let ocr = match self.kind {
                        CardType::SDHC => 0xC0,
                        _ => 0x80,
                    };
                    self.out.extend([ocr, 0xFF, 0x80, 0x00]);
                }
                (_, CMD9) => {
                    self.respond(R1_READY_STATE);
                    let csd = self.csd();
                    self.send_data(&csd);
                }
                (_, CMD13) => {
                    self.respond(R1_READY_STATE);
                    self.out.push_back(0x00);
                }
                (_, CMD17) => {
                    self.respond(R1_READY_STATE);
                    if !self.faults.no_data {
                        let block = self.block(self.address(arg));
                        self.send_data(&block);
                    }
                }
                (_, CMD18) => {
                    self.respond(R1_READY_STATE);
                    self.streaming = Some(self.address(arg));
                }
                (_, CMD12) => {
                    // The block being sent ends: the stuff byte, then the response
                    self.streaming = None;
                    self.out.clear();
                    self.out.extend([0xFF, 0xFF, R1_READY_STATE]);
                }
                (_, CMD24) | (_, CMD25) => {
                    self.respond(R1_READY_STATE);
                    self.receive = Receive::Token { multiple: index == CMD25, at: self.address(arg) };
                }
                _ => self.respond(R1_ILLEGAL_COMMAND),
            }
        }

        /// A byte clocked: the one the card sends, as it reads `input`
        fn clock(&mut self, input: u8) -> u8 {
            self.clocked += 1;
            if !self.selected {
                // MISO released: the pull-up
                return 0xFF;
            }
            if self.out.is_empty()
                && let Some(block) = self.streaming
            {
                self.streaming = Some(block + 1);
                let data = self.block(block);
                self.send_data(&data);
            }
            let output = self.out.pop_front().unwrap_or(0xFF);
            match self.receive {
                Receive::Command => {
                    if !self.cmd.is_empty() || input & 0xC0 == 0x40 {
                        self.cmd.push(input);
                        if self.cmd.len() == 6 {
                            self.command();
                        }
                    }
                }
                Receive::Token { multiple, at } => match input {
                    DATA_START_BLOCK if !multiple => self.receive = Receive::Data { multiple, at },
                    WRITE_MULTIPLE if multiple => self.receive = Receive::Data { multiple, at },
                    STOP_TRANSMISSION if multiple => {
                        self.receive = Receive::Command;
                        // Busy while it programs
                        self.out.extend([0xFF, 0x00, 0x00]);
                    }
                    _ => {}
                },
                Receive::Data { multiple, at } => {
                    self.data.push(input);
                    if self.data.len() == 514 {
                        let data = core::mem::take(&mut self.data);
                        let crc = u16::from_be_bytes([data[512], data[513]]);
                        let bad_crc = self.crc_on && crc != crc16(&data[..512]);
                        if bad_crc || self.faults.reject_writes {
                            // Rejected: CRC error
                            self.out.push_back(0x0B);
                            self.receive = Receive::Command;
                        } else {
                            let mut block = [0u8; 512];
                            block.copy_from_slice(&data[..512]);
                            self.blocks.insert(at, block);
                            // Accepted, then busy while it programs
                            self.out.extend([DATA_RES_ACCEPTED, 0x00, 0x00, 0x00]);
                            self.receive = match multiple {
                                true => Receive::Token { multiple, at: at + 1 },
                                false => Receive::Command,
                            };
                        }
                    }
                }
            }
            output
        }

        /// The commands received, by index (`ACMD`s as 0x80 | index)
        fn commands(&self) -> Vec<u8> {
            self.log.iter().map(|(index, _)| *index).collect()
        }
    }

    /// The SPI bus with the card on it
    struct CardSpi(Arc<Mutex<Card>>);

    impl embedded_hal_0::blocking::spi::Transfer<u8> for CardSpi {
        type Error = ();
        fn transfer<'w>(&mut self, words: &'w mut [u8]) -> Result<&'w [u8], ()> {
            let mut card = self.0.lock().map_err(|_| ())?;
            for word in words.iter_mut() {
                *word = card.clock(*word);
            }
            Ok(words)
        }
    }

    impl embedded_hal_0::blocking::spi::Write<u8> for CardSpi {
        type Error = ();
        fn write(&mut self, words: &[u8]) -> Result<(), ()> {
            let mut card = self.0.lock().map_err(|_| ())?;
            for word in words {
                card.clock(*word);
            }
            Ok(())
        }
    }

    /// The chip select of the card
    struct CardCs(Arc<Mutex<Card>>);

    impl embedded_hal_0::digital::v2::OutputPin for CardCs {
        type Error = ();
        fn set_low(&mut self) -> Result<(), ()> {
            self.0.lock().map_err(|_| ())?.selected = true;
            Ok(())
        }
        fn set_high(&mut self) -> Result<(), ()> {
            self.0.lock().map_err(|_| ())?.selected = false;
            Ok(())
        }
    }

    type SpiStrategy = hwa::AsyncHoldableStrategy<hwa::AsyncNoopMutexType, CardSpi>;

    /// The clock of the bus, as a board sets it
    fn set_clock(spi: &mut CardSpi, hz: u32) {
        if let Ok(mut card) = spi.0.lock() {
            card.clocks.push(hz);
        }
    }

    /// An adapter on the bus of `card`, the bus held (each expansion a static bus of its own)
    macro_rules! adapter {
        ($card:expr) => {{
            let spi = hwa::make_static_async_controller!("CardSpi", SpiStrategy, CardSpi($card.clone()));
            let adapter = SPIAdapter::new(spi, CardCs($card.clone())).with_frequency_control(set_clock, WORKING_CLOCK);
            let lock = adapter.do_lock().await.expect("the bus is free");
            adapter.do_hold(lock).expect("the bus is held");
            adapter
        }};
    }

    fn blocks(n: usize) -> Vec<Block> {
        (0..n).map(|_| Block::new()).collect()
    }

    /// Blocks with a content of their own
    fn written(n: usize, seed: u8) -> Vec<Block> {
        (0..n)
            .map(|i| {
                let mut block = Block::new();
                for (k, byte) in block.contents.iter_mut().enumerate() {
                    *byte = seed ^ (i * 31 + k) as u8;
                }
                block
            })
            .collect()
    }

    /// An SDHC card: identified (CMD0, CRC on, CMD8, ACMD41 until ready, CMD58: CCS), its capacity
    /// from a CSD v2, blocks read and written one and several at a time, addressed by block
    #[futures_test::test]
    async fn an_sdhc_card_is_read_and_written_by_block() {
        let card = Card::new(CardType::SDHC);
        let mut adapter = adapter!(card);

        // Identified by the first access (at the low clock, then the bus back to its working
        // clock); one block read
        let mut one = blocks(1);
        adapter.read(&mut one, BlockIdx(5)).expect("a block read");
        assert_eq!(one[0].contents, Card::pattern(5));
        {
            let card = card.lock().unwrap();
            assert_eq!(card.clocks, [SD_INIT_FREQUENCY, WORKING_CLOCK]);
            assert_eq!(
                card.commands(),
                [CMD0, CMD59, CMD8, CMD55, 0x80 | ACMD41, CMD55, 0x80 | ACMD41, CMD55, 0x80 | ACMD41, CMD58, CMD17]
            );
            assert!(card.crc_on, "CRC enabled");
        }
        assert_eq!(adapter.card_type.borrow().as_ref(), Some(&CardType::SDHC));
        // The capacity, once identified (unlike a read or a write, it does not identify the card:
        // embedded-sdmmc never asks it first)
        assert_eq!(adapter.num_blocks().map(|count| count.0).ok(), Some(8 * 1024));

        // Several blocks (CMD18 until CMD12)
        let mut three = blocks(3);
        adapter.read(&mut three, BlockIdx(10)).expect("three blocks read");
        for (i, block) in three.iter().enumerate() {
            assert_eq!(block.contents, Card::pattern(10 + i as u32), "block {}", 10 + i);
        }
        // Written: one (CMD24), several (ACMD23, CMD25 until the stop token), and read back
        let single = written(1, 0x5A);
        adapter.write(&single, BlockIdx(7)).expect("a block written");
        let several = written(3, 0xA5);
        adapter.write(&several, BlockIdx(20)).expect("three blocks written");
        let mut back = blocks(1);
        adapter.read(&mut back, BlockIdx(7)).expect("read back");
        assert_eq!(back[0].contents, single[0].contents);
        let mut back = blocks(3);
        adapter.read(&mut back, BlockIdx(20)).expect("read back");
        for (read, wrote) in back.iter().zip(several.iter()) {
            assert_eq!(read.contents, wrote.contents);
        }
        let card = card.lock().unwrap();
        // Addressed by block
        let addressed: Vec<(u8, u32)> = card
            .log
            .iter()
            .copied()
            .filter(|(index, _)| [CMD17, CMD18, CMD24, CMD25, 0x80 | ACMD23].contains(index))
            .collect();
        assert_eq!(
            addressed,
            [(CMD17, 5), (CMD18, 10), (CMD24, 7), (0x80 | ACMD23, 3), (CMD25, 20), (CMD17, 7), (CMD18, 20)]
        );
        assert_eq!(card.crc_errors, 0, "every command with its CRC7");
        assert!(card.log.iter().any(|(index, _)| *index == CMD12), "the multiple read stopped");
        assert!(card.blocks.len() == 4 && card.streaming.is_none());
        drop(card);
        assert!(!adapter.take_fault());
    }

    /// The standard capacity cards: addressed in bytes, their capacity from a CSD v1. An SD2 is
    /// told apart from an SDHC by its OCR (CMD58), an SD1 by CMD8 (illegal: no CMD58)
    #[futures_test::test]
    async fn standard_capacity_cards_are_addressed_in_bytes() {
        let sd2 = Card::new(CardType::SD2);
        let adapter = adapter!(sd2);
        let mut one = blocks(1);
        adapter.read(&mut one, BlockIdx(3)).expect("a block read");
        assert_eq!(one[0].contents, Card::pattern(3));
        adapter.write(&written(2, 1), BlockIdx(9)).expect("two blocks written");
        assert_eq!(adapter.num_blocks().map(|count| count.0).ok(), Some(1024 << 9));
        assert_eq!(adapter.card_type.borrow().as_ref(), Some(&CardType::SD2));
        {
            let card = sd2.lock().unwrap();
            assert!(card.log.contains(&(CMD17, 3 * 512)) && card.log.contains(&(CMD25, 9 * 512)));
            assert!(card.commands().contains(&CMD58));
        }

        let sd1 = Card::new(CardType::SD1);
        let adapter = adapter!(sd1);
        adapter.read(&mut one, BlockIdx(4)).expect("a block read");
        assert_eq!(one[0].contents, Card::pattern(4));
        assert_eq!(adapter.card_type.borrow().as_ref(), Some(&CardType::SD1));
        let card = sd1.lock().unwrap();
        assert!(card.log.contains(&(CMD17, 4 * 512)));
        assert!(!card.commands().contains(&CMD58), "an SD1 card has no OCR to read");
        // ACMD41 without HCS (an SD1 card does not know it)
        assert!(card.log.iter().any(|entry| *entry == (0x80 | ACMD41, 0)));
    }

    /// A read with a CRC error fails, and is noted: the card is identified again at the next
    /// access (it may have been replaced), which then succeeds
    #[futures_test::test]
    async fn a_crc_error_fails_the_read_and_the_card_is_identified_again() {
        let card = Card::new(CardType::SDHC);
        let mut adapter = adapter!(card);
        card.lock().unwrap().faults.bad_read_crc = true;
        let mut one = blocks(1);
        assert!(matches!(adapter.read(&mut one, BlockIdx(1)), Err(Error::CrcError(_, _))));
        assert!(adapter.take_fault(), "the failure is noted");
        assert!(!adapter.take_fault(), "and forgotten once taken");
        assert!(adapter.card_type.borrow().is_none(), "the card is forgotten");

        card.lock().unwrap().faults.bad_read_crc = false;
        adapter.read(&mut one, BlockIdx(1)).expect("read once identified again");
        assert_eq!(one[0].contents, Card::pattern(1));
        let identified = card.lock().unwrap().commands().iter().filter(|index| **index == CMD0).count();
        assert_eq!(identified, 2);
        assert!(!adapter.take_fault());

        // As after `reset_card` (a card put in)
        adapter.reset_card();
        adapter.read(&mut one, BlockIdx(2)).expect("read once identified again");
        let identified = card.lock().unwrap().commands().iter().filter(|index| **index == CMD0).count();
        assert_eq!(identified, 3);
    }

    /// A block the card rejects (its data response) fails the write, one or several blocks
    #[futures_test::test]
    async fn a_rejected_block_fails_the_write() {
        let card = Card::new(CardType::SDHC);
        let mut adapter = adapter!(card);
        adapter.write(&written(1, 0), BlockIdx(0)).expect("a block written");
        card.lock().unwrap().faults.reject_writes = true;
        assert!(matches!(adapter.write(&written(1, 1), BlockIdx(1)), Err(Error::WriteError)));
        assert!(adapter.take_fault());
        assert!(matches!(adapter.write(&written(2, 2), BlockIdx(2)), Err(Error::WriteError)));
        assert!(adapter.take_fault());
        assert_eq!(card.lock().unwrap().blocks.len(), 1, "nothing written but the first block");
    }

    /// A card that never sends the data asked for: the read gives up (bounded), noted
    #[futures_test::test]
    async fn a_read_without_data_times_out() {
        let card = Card::new(CardType::SDHC);
        let mut adapter = adapter!(card);
        card.lock().unwrap().faults.no_data = true;
        let started = std::time::Instant::now();
        let mut one = blocks(1);
        assert!(matches!(adapter.read(&mut one, BlockIdx(1)), Err(Error::TimeoutReadBuffer)));
        assert!(adapter.take_fault());
        assert!(started.elapsed() < std::time::Duration::from_secs(5));
    }

    /// Offline every access fails at once: the bus is not touched, no fault is noted. Online
    /// again, the card is used as before
    #[futures_test::test]
    async fn offline_the_card_is_not_touched() {
        let card = Card::new(CardType::SDHC);
        let mut adapter = adapter!(card);
        let mut one = blocks(1);
        adapter.read(&mut one, BlockIdx(1)).expect("a block read");
        adapter.set_offline(true);
        let clocked = card.lock().unwrap().clocked;
        assert!(matches!(adapter.read(&mut one, BlockIdx(1)), Err(Error::CardNotFound)));
        assert!(matches!(adapter.write(&written(1, 0), BlockIdx(1)), Err(Error::CardNotFound)));
        assert!(matches!(adapter.num_blocks(), Err(Error::CardNotFound)));
        assert_eq!(card.lock().unwrap().clocked, clocked, "the bus was used offline");
        assert!(!adapter.take_fault(), "offline is not a fault");
        adapter.set_offline(false);
        adapter.read(&mut one, BlockIdx(1)).expect("a block read online again");
    }

    /// The bus released and retained again (as the card controller does around its accesses)
    #[futures_test::test]
    async fn the_bus_is_released_and_retained() {
        let card = Card::new(CardType::SDHC);
        let adapter = adapter!(card);
        let mut one = blocks(1);
        adapter.read(&mut one, BlockIdx(1)).expect("a block read");
        adapter.do_release().expect("released");
        adapter.retain().await;
        adapter.read(&mut one, BlockIdx(2)).expect("a block read once retained");
        assert_eq!(one[0].contents, Card::pattern(2));
        adapter.release();
    }
}
