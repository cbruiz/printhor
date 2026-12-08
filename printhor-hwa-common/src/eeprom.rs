//! Generic async driver for the I2C 24Cxx EEPROM family, as found in many 3D printer boards (SKR
//! Mini E3 V3, MKS Robin Nano V3.x: AT24C32; MKS Robin Nano V1.2: AT24C16...).
//!
//! The addressing follows the size: the 24C32 and larger take a two-byte memory address; the
//! 24C01 to 24C16 (up to 2 KB) one byte, the bits above it (A8..A10) selecting a 256-byte block
//! through the low bits of the device address (a 24C16 answers on 0x50 to 0x57).
//!
//! The driver is fully async: bus transfers are performed through
//! [embedded_hal_async::i2c::I2c] and the internal write cycle of the chip is awaited with an
//! async delay ([embassy_time::Delay] by default), so the executor is never blocked.
//!
//! Writes are page oriented and differential: each page is read first and only rewritten when
//! its content changes. This reduces both the wear of the cells and the latency of storing the
//! settings (an unchanged `M500` costs just the reads). Every written page is read back to
//! verify it, which also polls the end of the internal write cycle.
use crate::traits::{AsyncEeprom, EepromError};
use embedded_hal_async::delay::DelayNs;

/// The default 7-bit I2C address of a 24Cxx chip with A0..A2 tied to ground
pub const DEFAULT_I2C_24CXX_ADDRESS: u8 = 0x50;

/// Maximum time (ms) a write cycle may last before giving up (datasheets: 5ms-10ms)
const WRITE_CYCLE_TIMEOUT_MS: u64 = 20;

/// Async driver for an I2C 24Cxx EEPROM.
///
/// * `SIZE`: capacity in bytes (e.g. 4096 for an AT24C32). Up to 2048 (24C16), one-byte memory
///   addresses with the block in the device address; above, two-byte memory addresses
/// * `PAGE`: write page size in bytes (e.g. 32 for an AT24C32). At most 64.
/// * `D`: the async delay used to await the write cycles
pub struct I2cEeprom24x<I2C, const SIZE: usize, const PAGE: usize, D = embassy_time::Delay>
where
    I2C: embedded_hal_async::i2c::I2c,
    D: DelayNs,
{
    i2c: I2C,
    address: u8,
    delay: D,
}

/// AT24C16 (2KB, 16-byte pages: one-byte memory addresses, eight 256-byte blocks)
pub type At24c16<I2C> = I2cEeprom24x<I2C, 2048, 16>;

/// AT24C32 (4KB, 32-byte pages)
pub type At24c32<I2C> = I2cEeprom24x<I2C, 4096, 32>;

/// AT24C64 (8KB, 32-byte pages)
pub type At24c64<I2C> = I2cEeprom24x<I2C, 8192, 32>;

impl<I2C, const SIZE: usize, const PAGE: usize> I2cEeprom24x<I2C, SIZE, PAGE>
where
    I2C: embedded_hal_async::i2c::I2c,
{
    pub const fn new(i2c: I2C, address: u8) -> Self {
        Self::new_with_delay(i2c, address, embassy_time::Delay)
    }
}

impl<I2C, const SIZE: usize, const PAGE: usize, D> I2cEeprom24x<I2C, SIZE, PAGE, D>
where
    I2C: embedded_hal_async::i2c::I2c,
    D: DelayNs,
{
    const VALID_PAGE: () = assert!(
        PAGE > 0
            && PAGE <= 64
            && SIZE.is_multiple_of(PAGE)
            && SIZE <= 65536
            && (!Self::ONE_BYTE_ADDRESS || 256 % PAGE == 0)
    );

    /// The 24C01 to 24C16 (up to 2 KB) take a one-byte memory address
    const ONE_BYTE_ADDRESS: bool = SIZE <= 2048;

    /// The device address and the memory address (its first `len` bytes) of `offset`
    fn addressing(&self, offset: usize) -> (u8, [u8; 2], usize) {
        if Self::ONE_BYTE_ADDRESS {
            // A8..A10 in the device address: the 256-byte block
            (self.address | ((offset >> 8) as u8 & 0x07), [offset as u8, 0], 1)
        } else {
            (self.address, (offset as u16).to_be_bytes(), 2)
        }
    }

    /// The longest read from `offset`: a one-byte address does not go beyond its 256-byte block
    fn read_span(offset: usize) -> usize {
        match Self::ONE_BYTE_ADDRESS {
            true => 256 - offset % 256,
            false => usize::MAX,
        }
    }

    pub const fn new_with_delay(i2c: I2C, address: u8, delay: D) -> Self {
        #[allow(clippy::let_unit_value)]
        let _ = Self::VALID_PAGE;
        Self { i2c, address, delay }
    }

    async fn raw_read(&mut self, offset: usize, buffer: &mut [u8]) -> Result<(), EepromError> {
        let (device, addr, len) = self.addressing(offset);
        self.i2c
            .write_read(device, &addr[..len], buffer)
            .await
            .map_err(|_| EepromError::Bus)
    }

    /// Writes (at most) one page and waits for the write cycle to complete, verifying the data
    async fn write_page(&mut self, offset: usize, data: &[u8]) -> Result<(), EepromError> {
        let mut frame = [0u8; 66];
        let (device, addr, len) = self.addressing(offset);
        frame[..len].copy_from_slice(&addr[..len]);
        frame[len..len + data.len()].copy_from_slice(data);
        self.i2c
            .write(device, &frame[..len + data.len()])
            .await
            .map_err(|_| EepromError::Bus)?;
        // While the internal write cycle is in progress the chip does not acknowledge its
        // address: the read-back fails until the cycle ends
        let mut readback = [0u8; 64];
        let readback = &mut readback[..data.len()];
        for _ in 0..WRITE_CYCLE_TIMEOUT_MS {
            self.delay.delay_ms(1).await;
            if self.raw_read(offset, readback).await.is_ok() {
                return match readback == data {
                    true => Ok(()),
                    false => Err(EepromError::Bus),
                };
            }
        }
        Err(EepromError::Timeout)
    }
}

impl<I2C, const SIZE: usize, const PAGE: usize, D> AsyncEeprom for I2cEeprom24x<I2C, SIZE, PAGE, D>
where
    I2C: embedded_hal_async::i2c::I2c,
    D: DelayNs,
{
    fn capacity(&self) -> usize {
        SIZE
    }

    async fn read(&mut self, offset: usize, buffer: &mut [u8]) -> Result<(), EepromError> {
        if offset.checked_add(buffer.len()).is_none_or(|end| end > SIZE) {
            return Err(EepromError::OutOfBounds);
        }
        // Sequential reads have no page boundaries, but some I2C peripherals limit the length
        // of a single transfer (and a one-byte address its block)
        let mut done = 0;
        while done < buffer.len() {
            let at = offset + done;
            let len = (buffer.len() - done).min(128).min(Self::read_span(at));
            self.raw_read(at, &mut buffer[done..done + len]).await?;
            done += len;
        }
        Ok(())
    }

    async fn write(&mut self, offset: usize, data: &[u8]) -> Result<(), EepromError> {
        if offset.checked_add(data.len()).is_none_or(|end| end > SIZE) {
            return Err(EepromError::OutOfBounds);
        }
        let mut current = [0u8; 64];
        let mut done = 0;
        while done < data.len() {
            let at = offset + done;
            // A page write must not cross a page boundary (it would wrap around the page)
            let len = (PAGE - at % PAGE).min(data.len() - done);
            let chunk = &data[done..done + len];
            let current = &mut current[..len];
            // Differential write: unchanged pages are not rewritten
            if self.raw_read(at, current).await.is_err() || current != chunk {
                self.write_page(at, chunk).await?;
            }
            done += len;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use embedded_hal_async::i2c::{ErrorType, Operation, SevenBitAddress};

    /// A simulated 24C32 (or, with `small`, a 24C16: one-byte addresses, the block in the device
    /// address and sequential reads that wrap around their block, the strictest behaviour): a
    /// write cycle keeps the chip busy (NACK) for `busy_polls` accesses
    struct FakeChip {
        mem: [u8; 4096],
        pointer: usize,
        busy: u8,
        busy_polls: u8,
        page_writes: usize,
        small: bool,
    }

    #[derive(Debug)]
    struct Nack;
    impl embedded_hal_async::i2c::Error for Nack {
        fn kind(&self) -> embedded_hal_async::i2c::ErrorKind {
            embedded_hal_async::i2c::ErrorKind::NoAcknowledge(
                embedded_hal_async::i2c::NoAcknowledgeSource::Address,
            )
        }
    }

    impl ErrorType for FakeChip {
        type Error = Nack;
    }

    impl embedded_hal_async::i2c::I2c<SevenBitAddress> for FakeChip {
        async fn transaction(
            &mut self,
            address: u8,
            operations: &mut [Operation<'_>],
        ) -> Result<(), Self::Error> {
            let (page_size, address_len) = match self.small {
                true => (16, 1),
                false => (32, 2),
            };
            match self.small {
                true => assert_eq!(address & !0x07, DEFAULT_I2C_24CXX_ADDRESS),
                false => assert_eq!(address, DEFAULT_I2C_24CXX_ADDRESS),
            }
            if self.busy > 0 {
                self.busy -= 1;
                return Err(Nack);
            }
            for op in operations {
                match op {
                    Operation::Write(bytes) => {
                        self.pointer = match self.small {
                            true => ((address as usize & 0x07) << 8) | bytes[0] as usize,
                            false => u16::from_be_bytes([bytes[0], bytes[1]]) as usize,
                        };
                        if bytes.len() > address_len {
                            let page = self.pointer - self.pointer % page_size;
                            for (i, b) in bytes[address_len..].iter().enumerate() {
                                // Wraps around the page, as the real chip does
                                self.mem[page + (self.pointer % page_size + i) % page_size] = *b;
                            }
                            self.page_writes += 1;
                            self.busy = self.busy_polls;
                        }
                    }
                    Operation::Read(buffer) => {
                        for b in buffer.iter_mut() {
                            *b = self.mem[self.pointer % 4096];
                            self.pointer = match self.small {
                                // Within its block
                                true => (self.pointer & !0xFF) | ((self.pointer + 1) & 0xFF),
                                false => self.pointer + 1,
                            };
                        }
                    }
                }
            }
            Ok(())
        }
    }

    struct NoDelay;
    impl DelayNs for NoDelay {
        async fn delay_ns(&mut self, _ns: u32) {}
    }

    fn chip() -> I2cEeprom24x<FakeChip, 4096, 32, NoDelay> {
        I2cEeprom24x::new_with_delay(
            FakeChip {
                mem: [0xFF; 4096],
                pointer: 0,
                busy: 0,
                busy_polls: 3,
                page_writes: 0,
                small: false,
            },
            DEFAULT_I2C_24CXX_ADDRESS,
            NoDelay,
        )
    }

    fn chip_24c16() -> I2cEeprom24x<FakeChip, 2048, 16, NoDelay> {
        I2cEeprom24x::new_with_delay(
            FakeChip {
                mem: [0xFF; 4096],
                pointer: 0,
                busy: 0,
                busy_polls: 3,
                page_writes: 0,
                small: true,
            },
            DEFAULT_I2C_24CXX_ADDRESS,
            NoDelay,
        )
    }

    /// The 24C16: one-byte addresses, the block in the device address, reads split at the blocks
    #[futures_test::test]
    async fn the_24c16_across_its_blocks() {
        let mut e = chip_24c16();
        assert_eq!(e.capacity(), 2048);
        let data: [u8; 600] = core::array::from_fn(|i| (i * 7) as u8);
        // From block 0 to block 3, unaligned
        e.write(200, &data).await.unwrap();
        assert_eq!(&e.i2c.mem[200..800], &data[..]);
        assert!(e.i2c.mem[..200].iter().chain(&e.i2c.mem[800..2048]).all(|b| *b == 0xFF));
        let mut back = [0u8; 600];
        e.read(200, &mut back).await.unwrap();
        assert_eq!(back, data);
        // 8 bytes to the first page boundary, then 37 full pages and 0 left: 38 pages
        assert_eq!(e.i2c.page_writes, 38);
        // The last byte of the last block
        e.write(2047, &[0x5A]).await.unwrap();
        let mut last = [0u8; 1];
        e.read(2047, &mut last).await.unwrap();
        assert_eq!(last[0], 0x5A);
        assert_eq!(e.write(2047, &[0u8; 2]).await, Err(EepromError::OutOfBounds));
    }

    #[futures_test::test]
    async fn write_read_across_pages() {
        let mut e = chip();
        assert_eq!(e.capacity(), 4096);
        let data: [u8; 100] = core::array::from_fn(|i| i as u8);
        // Unaligned: spans 5 pages (20 + 32 + 32 + 16)
        e.write(12, &data).await.unwrap();
        let mut back = [0u8; 100];
        e.read(12, &mut back).await.unwrap();
        assert_eq!(back, data);
        assert_eq!(e.i2c.page_writes, 4);
        // Rewriting the same content does not write any page
        e.write(12, &data).await.unwrap();
        assert_eq!(e.i2c.page_writes, 4);
        // A single changed byte rewrites a single page
        let mut changed = data;
        changed[50] = 0;
        e.write(12, &changed).await.unwrap();
        assert_eq!(e.i2c.page_writes, 5);
    }

    #[futures_test::test]
    async fn out_of_bounds_and_timeout() {
        let mut e = chip();
        assert_eq!(e.write(4090, &[0u8; 7]).await, Err(EepromError::OutOfBounds));
        let mut b = [0u8; 2];
        assert_eq!(e.read(4095, &mut b).await, Err(EepromError::OutOfBounds));
        e.i2c.busy_polls = 100;
        assert_eq!(e.write(0, &[1u8]).await, Err(EepromError::Timeout));
    }
}
