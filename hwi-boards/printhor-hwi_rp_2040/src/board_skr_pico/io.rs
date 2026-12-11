//! IO wrappers for the BTT SKR Pico V1.0 (RP2040)
#[allow(unused)]
use printhor_hwa_common as hwa;

#[cfg(feature = "with-serial-usb")]
pub(crate) use crate::serial_usb;

#[cfg(feature = "with-serial-port-1")]
pub mod serial_port_1 {
    use printhor_hwa_common as hwa;

    /// The reception side of UART0 (Raspberry Pi header). Interrupt driven, into a ring buffer: no
    /// byte is lost while the G-code processor is busy
    pub struct SerialPort1RxInputStream {
        receiver: embassy_rp::uart::BufferedUartRx,
    }

    impl SerialPort1RxInputStream {
        pub fn new(receiver: embassy_rp::uart::BufferedUartRx) -> Self {
            Self { receiver }
        }
    }

    impl async_gcode::ByteStream for SerialPort1RxInputStream {
        type Item = Result<u8, async_gcode::Error>;

        async fn next(&mut self) -> Option<Self::Item> {
            let mut buff = [0u8; 1];
            loop {
                match embedded_io_async::Read::read(&mut self.receiver, &mut buff).await {
                    Ok(1) => return Some(Ok(buff[0])),
                    Ok(_) => {}
                    // Line errors (framing/noise/overrun/break) are recoverable: the byte is
                    // dropped instead of ending the stream
                    Err(_e) => hwa::warn!("SerialPort1 rx error: {:?}", _e),
                }
            }
        }

        async fn recovery_check(&mut self) {}
    }
}

#[cfg(feature = "with-trinamic")]
pub mod trinamic {
    use embassy_time::{Duration, with_timeout};
    use embedded_io_async::{Read, Write};
    use printhor_hwa_common as hwa;

    /// Longest wait for the first byte of a reply
    const REPLY_TIMEOUT_MS: u64 = 50;

    /// The single-wire UART of the four TMC2209 (UART1: TX GPIO8 through 1K, RX GPIO9). The
    /// receiver sees every byte sent (echo) before the reply of the driver, as on the SKR Mini E3:
    /// the datagram reader skips them (a reply starts with the master address 0xFF)
    pub struct TrinamicUartWrapper {
        uart: embassy_rp::uart::BufferedUart,
        /// The time of a byte (start + 8 data + stop bits)
        byte_time: Duration,
    }

    impl TrinamicUartWrapper {
        pub fn new(uart: embassy_rp::uart::BufferedUart, baud_rate: u32) -> Self {
            Self {
                uart,
                byte_time: Duration::from_micros((10_000_000 + baud_rate as u64 - 1) / baud_rate as u64),
            }
        }

        /// Drops whatever is pending in the reception buffer (the echo and the replies of the
        /// previous datagrams) and the latched line errors
        async fn discard_pending(&mut self) {
            let mut buff = [0u8; 16];
            while with_timeout(Duration::from_ticks(0), self.uart.read(&mut buff)).await.is_ok() {}
        }
    }

    impl hwa::traits::TrinamicUartTrait for TrinamicUartWrapper {
        /// The addresses of the SKR Pico drivers (MS1/MS2 strapping)
        fn get_tmc_address(&self, _coord: hwa::CoordSel) -> Result<u8, ()> {
            #[cfg(feature = "with-x-axis")]
            if _coord == hwa::CoordSel::X {
                return Ok(0);
            }
            #[cfg(feature = "with-y-axis")]
            if _coord == hwa::CoordSel::Y {
                return Ok(2);
            }
            #[cfg(feature = "with-z-axis")]
            if _coord == hwa::CoordSel::Z {
                return Ok(1);
            }
            #[cfg(feature = "with-e-axis")]
            if _coord == hwa::CoordSel::E {
                return Ok(3);
            }
            hwa::error!("[TrinamicUartWrapper] Unknown TMC stepper axis requested: {:?}", _coord);
            Err(())
        }

        /// Reads what arrives until the line stays idle for a few byte times
        async fn read_until_idle(&mut self, buffer: &mut [u8]) -> Result<usize, hwa::uart::SerialError> {
            let mut n = match with_timeout(Duration::from_millis(REPLY_TIMEOUT_MS), self.uart.read(buffer)).await {
                Ok(Ok(n)) => n,
                Ok(Err(_e)) => {
                    hwa::debug!("[TrinamicUartWrapper] Error: {:?}", _e);
                    return Err(hwa::uart::SerialError::Framing);
                }
                Err(_) => return Err(hwa::uart::SerialError::Timeout),
            };
            // The reply starts 8 bit times (SENDDELAY) after the request
            let idle = self.byte_time * 4 + Duration::from_micros(500);
            while n < buffer.len() {
                match with_timeout(idle, self.uart.read(&mut buffer[n..])).await {
                    Ok(Ok(k)) => n += k,
                    Ok(Err(_e)) => {
                        hwa::debug!("[TrinamicUartWrapper] Error: {:?}", _e);
                        return Err(hwa::uart::SerialError::Framing);
                    }
                    Err(_) => break,
                }
            }
            Ok(n)
        }

        async fn write(&mut self, buffer: &[u8]) -> Result<(), hwa::uart::SerialError> {
            self.discard_pending().await;
            self.uart.write_all(buffer).await.map_err(|_| hwa::uart::SerialError::Framing)
        }

        async fn flush(&mut self) -> Result<(), hwa::uart::SerialError> {
            Write::flush(&mut self.uart).await.map_err(|_| hwa::uart::SerialError::Framing)
        }
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-fan-layer",
        feature = "with-fan-extra-1", feature = "with-probe", feature = "with-coolant",
        feature = "with-laser-or-spindle"))] {

        pub mod pwm {
            use printhor_hwa_common as hwa;
            use embassy_rp::pwm::{Config, Pwm};

            /// An output of a [PwmBank]: the slice (its index in the bank) and its channel
            #[derive(Clone, Copy, PartialEq, Eq, Debug)]
            #[cfg_attr(feature = "with-defmt", derive(defmt::Format))]
            pub struct PwmBankChannel {
                slot: u8,
                b: bool,
            }

            impl PwmBankChannel {
                /// Channel A of the slice `slot` of the bank
                pub const fn a(slot: u8) -> Self {
                    Self { slot, b: false }
                }
                /// Channel B of the slice `slot` of the bank
                pub const fn b(slot: u8) -> Self {
                    Self { slot, b: true }
                }
                #[inline(always)]
                fn index(&self) -> (usize, usize) {
                    (self.slot as usize, self.b as usize)
                }
            }

            /// Some PWM slices with the same frequency, as the single timer with several channels of
            /// other MCUs (the [hwa::traits::Pwm] of the heaters, fans and servos). The duty is in
            /// counts: `0` always low, [hwa::traits::Pwm::get_max_duty] always high. A disabled
            /// channel is driven low.
            pub struct PwmBank<const N: usize> {
                slices: [Option<Pwm<'static>>; N],
                config: Config,
                frequency: u32,
                duty: [[u16; 2]; N],
                enabled: [[bool; 2]; N],
            }

            impl<const N: usize> PwmBank<N> {
                /// The bank of `slices` (outputs low) at `frequency_hz`
                pub fn new(slices: [Option<Pwm<'static>>; N], frequency_hz: u32) -> Self {
                    let mut bank = Self {
                        slices,
                        config: period_config(frequency_hz),
                        frequency: frequency_hz,
                        duty: [[0; 2]; N],
                        enabled: [[false; 2]; N],
                    };
                    for slot in 0..N {
                        bank.apply(slot);
                    }
                    bank
                }

                /// Writes the compare values of the slice. They are double buffered by the
                /// hardware: the change is applied at the end of the period (no truncated pulse)
                #[unsafe(link_section = ".data.ram_func")]
                fn apply(&mut self, slot: usize) {
                    if let Some(pwm) = self.slices[slot].as_mut() {
                        let mut config = self.config.clone();
                        config.compare_a = if self.enabled[slot][0] { self.duty[slot][0] } else { 0 };
                        config.compare_b = if self.enabled[slot][1] { self.duty[slot][1] } else { 0 };
                        pwm.set_config(&config);
                    }
                }

                fn max_duty(&self) -> u16 {
                    // `top + 1` keeps the output always high (top is at most 0xFFFE)
                    self.config.top + 1
                }
            }

            /// The divider and the top of a PWM of `frequency_hz` (no phase correction): the smallest
            /// integer divider whose period fits the 16 bits counter, which gives the finest duty
            /// resolution. E.g. 100 Hz at 133 MHz: divider 21, top 63332; 50 Hz: 41 and 64877
            fn period_config(frequency_hz: u32) -> Config {
                let cycles = embassy_rp::clocks::clk_sys_freq() / frequency_hz.max(1);
                let divider = cycles.div_ceil(0xFFFF).clamp(1, 255);
                let mut config = Config::default();
                config.divider = config.divider * (divider as u16);
                config.top = ((cycles / divider).clamp(2, 0xFFFF) - 1) as u16;
                config.compare_a = 0;
                config.compare_b = 0;
                config
            }

            impl<const N: usize> hwa::traits::Pwm for PwmBank<N> {
                type Channel = PwmBankChannel;
                /// The frequency (Hz)
                type Time = u32;
                type Duty = u16;

                #[unsafe(link_section = ".data.ram_func")]
                fn disable(&mut self, channel: Self::Channel) {
                    let (slot, ch) = channel.index();
                    if self.enabled[slot][ch] {
                        self.enabled[slot][ch] = false;
                        self.apply(slot);
                    }
                }

                #[unsafe(link_section = ".data.ram_func")]
                fn enable(&mut self, channel: Self::Channel) {
                    let (slot, ch) = channel.index();
                    if !self.enabled[slot][ch] {
                        self.enabled[slot][ch] = true;
                        self.apply(slot);
                    }
                }

                fn get_period(&self) -> Self::Time {
                    self.frequency
                }

                fn get_duty(&self, channel: Self::Channel) -> Self::Duty {
                    let (slot, ch) = channel.index();
                    self.duty[slot][ch]
                }

                fn get_max_duty(&self) -> Self::Duty {
                    self.max_duty()
                }

                #[unsafe(link_section = ".data.ram_func")]
                fn set_duty(&mut self, channel: Self::Channel, duty: Self::Duty) {
                    let (slot, ch) = channel.index();
                    let duty = duty.min(self.max_duty());
                    if self.duty[slot][ch] != duty {
                        self.duty[slot][ch] = duty;
                        if self.enabled[slot][ch] {
                            self.apply(slot);
                        }
                    }
                }

                /// Changes the frequency (Hz) of every slice of the bank, keeping the duty cycles
                fn set_period<P>(&mut self, period: P)
                where
                    P: Into<Self::Time>,
                {
                    let frequency = period.into();
                    let former_max = self.max_duty() as u32;
                    self.config = period_config(frequency);
                    self.frequency = frequency;
                    let max = self.max_duty() as u32;
                    for slot in 0..N {
                        for ch in 0..2 {
                            self.duty[slot][ch] = ((self.duty[slot][ch] as u32 * max) / former_max) as u16;
                        }
                        self.apply(slot);
                    }
                }
            }
        }
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed"))] {
        pub mod adc {
            use printhor_hwa_common as hwa;

            /// Conversions averaged per reading: the RP2040 ADC is noisy (and has a few missing
            /// codes, errata RP2040-E11). Each conversion takes 2 µs (96 cycles at 48 MHz)
            const OVERSAMPLING: u32 = 16;

            /// The 12 bits ADC. The thermistors (4.7K pull-up to 3.3V, NTC to GND) are read
            /// ratiometrically: the reference (ADC_VREF) is the same 3.3V. It is the nominal one in
            /// `M802`: the RP2040 has no internal reference to measure it with
            pub struct AdcWrapper {
                adc: embassy_rp::adc::Adc<'static, embassy_rp::adc::Async>,
            }

            impl AdcWrapper {
                pub fn new(adc: embassy_rp::adc::Adc<'static, embassy_rp::adc::Async>) -> Self {
                    Self { adc }
                }
            }

            impl hwa::traits::UnifiedAdc16 for AdcWrapper {
                type VRefPin = ();
                type SamplePin = embassy_rp::adc::Channel<'static>;

                /// The average of the good conversions. 0 (a shorted thermistor: the heater is
                /// turned off by its max. temperature protection) when all of them failed
                async fn read_adc(&mut self, pin: &mut Self::SamplePin) -> u16 {
                    let mut sum = 0u32;
                    let mut good = 0u32;
                    for _ in 0..OVERSAMPLING {
                        if let Ok(sample) = self.adc.read(pin).await {
                            sum += sample as u32;
                            good += 1;
                        }
                    }
                    match good {
                        0 => 0,
                        _ => ((sum + good / 2) / good) as u16,
                    }
                }
            }
        }
    }
}

#[cfg(feature = "with-eeprom")]
pub mod eeprom {
    use printhor_hwa_common as hwa;
    use hwa::traits::EepromError;

    /// The flash size assumed (the memory layout, `skr-pico/memory.x`, is made for it)
    pub const FLASH_SIZE: usize = 2 * 1024 * 1024;
    const SECTOR: usize = embassy_rp::flash::ERASE_SIZE;
    /// The last sector of the first 2 MB (kept out of the image by the memory layout)
    const SETTINGS_OFFSET: u32 = (FLASH_SIZE - SECTOR) as u32;

    pub type Flash = embassy_rp::flash::Flash<
        'static, embassy_rp::peripherals::FLASH, embassy_rp::flash::Blocking, FLASH_SIZE
    >;

    /// The settings (M500/M501) in a flash sector, as an EEPROM of 4 KB.
    ///
    /// A write erases and programs the whole sector when its content changes (an unchanged `M500`
    /// costs just a read). The flash can not be read (nor the code run from it) while it is erased
    /// or programmed: the interrupts are disabled meanwhile, ~50 ms (up to ~400 ms), during which
    /// the steps and the USB stop. So the settings must be stored while the machine is idle (as
    /// Marlin's flash EEPROM emulation).
    pub struct FlashEeprom {
        flash: Flash,
    }

    impl FlashEeprom {
        pub fn new(flash: Flash) -> Self {
            Self { flash }
        }

        fn check_bounds(offset: usize, len: usize) -> Result<(), EepromError> {
            match offset.checked_add(len) {
                Some(end) if end <= SECTOR => Ok(()),
                _ => Err(EepromError::OutOfBounds),
            }
        }

        /// Synchronous (and not inlined): the image of the sector lives on the stack only during
        /// the rewrite, not in the state of the futures
        #[inline(never)]
        fn rewrite(&mut self, offset: usize, data: &[u8]) -> Result<(), EepromError> {
            let mut sector = [0u8; SECTOR];
            self.flash
                .blocking_read(SETTINGS_OFFSET, &mut sector)
                .map_err(|_| EepromError::Bus)?;
            if &sector[offset..offset + data.len()] == data {
                return Ok(());
            }
            sector[offset..offset + data.len()].copy_from_slice(data);
            self.flash
                .blocking_erase(SETTINGS_OFFSET, SETTINGS_OFFSET + SECTOR as u32)
                .map_err(|_| EepromError::Bus)?;
            self.flash
                .blocking_write(SETTINGS_OFFSET, &sector)
                .map_err(|_| EepromError::Bus)?;
            // Verified
            let mut readback = [0u8; 64];
            for (i, chunk) in sector.chunks(readback.len()).enumerate() {
                let readback = &mut readback[..chunk.len()];
                self.flash
                    .blocking_read(SETTINGS_OFFSET + (i * 64) as u32, readback)
                    .map_err(|_| EepromError::Bus)?;
                if readback != chunk {
                    return Err(EepromError::Bus);
                }
            }
            Ok(())
        }
    }

    impl hwa::traits::AsyncEeprom for FlashEeprom {
        fn capacity(&self) -> usize {
            SECTOR
        }

        async fn read(&mut self, offset: usize, buffer: &mut [u8]) -> Result<(), EepromError> {
            Self::check_bounds(offset, buffer.len())?;
            self.flash
                .blocking_read(SETTINGS_OFFSET + offset as u32, buffer)
                .map_err(|_| EepromError::Bus)
        }

        async fn write(&mut self, offset: usize, data: &[u8]) -> Result<(), EepromError> {
            Self::check_bounds(offset, data.len())?;
            self.rewrite(offset, data)
        }
    }
}
