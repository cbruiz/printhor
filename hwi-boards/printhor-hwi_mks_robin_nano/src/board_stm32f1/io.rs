//! IO devices of the MKS Robin Nano V1.2 (STM32F103VET6): serial ports, ADC and the software PWM

/// The USB port of the board as `with-serial-usb`: a CH340 (USB to UART) on USART3. The same
/// stream as the serial port 1, with the transmitter of a USB port (`write_packet`)
#[cfg(feature = "with-serial-usb")]
pub mod serial_usb {
    use printhor_hwa_common as hwa;

    pub struct SerialUsbTx {
        tx: embassy_stm32::usart::UartTx<'static, embassy_stm32::mode::Async>,
    }

    impl SerialUsbTx {
        pub fn new(tx: embassy_stm32::usart::UartTx<'static, embassy_stm32::mode::Async>) -> Self {
            Self { tx }
        }

        /// The packets of the USB serial (at most 64 bytes, see `GCodeProcessor::write`) go out as
        /// they come: the CH340 makes the USB packets. An empty one (the end of a transfer on a
        /// native USB) sends nothing
        pub async fn write_packet(&mut self, data: &[u8]) -> Result<(), embassy_stm32::usart::Error> {
            if data.is_empty() {
                return Ok(());
            }
            self.tx.write(data).await
        }
    }

    pub struct SerialUsbInputStream {
        receiver: embassy_stm32::usart::RingBufferedUartRx<'static>,
    }

    impl SerialUsbInputStream {
        pub fn new(receiver: embassy_stm32::usart::UartRx<'static, embassy_stm32::mode::Async>) -> Self {
            type BufferType = [u8; crate::board::SERIAL_USB_RX_BUFFER_SIZE];

            Self {
                receiver: receiver.into_ring_buffered(hwa::make_static_ref!(
                    "SerialUsbRXRingBuff",
                    BufferType,
                    [0; crate::board::SERIAL_USB_RX_BUFFER_SIZE]
                )),
            }
        }
    }

    impl async_gcode::ByteStream for SerialUsbInputStream {
        type Item = Result<u8, async_gcode::Error>;

        async fn next(&mut self) -> Option<Self::Item> {
            use embedded_io_async::Read;

            let mut buff: [u8; 1] = [0; 1];
            match self.receiver.read_exact(&mut buff).await {
                Ok(_r) => Some(Ok(buff[0])),
                Err(_e) => None,
            }
        }

        async fn recovery_check(&mut self) {}
    }
}

#[cfg(feature = "with-serial-port-1")]
pub mod serial_port_1 {
    use printhor_hwa_common as hwa;
    use hwa::HwiContract;

    pub struct SerialPort1RxInputStream {
        receiver: embassy_stm32::usart::RingBufferedUartRx<'static>,
    }

    impl SerialPort1RxInputStream {
        pub fn new(receiver: embassy_stm32::usart::UartRx<'static, embassy_stm32::mode::Async>) -> Self {
            type BufferType = [u8; <crate::Contract as HwiContract>::SERIAL_PORT1_RX_BUFFER_SIZE];

            Self {
                receiver: receiver.into_ring_buffered(hwa::make_static_ref!(
                    "SerialPort1RXRingBuff",
                    BufferType,
                    [0; <crate::Contract as HwiContract>::SERIAL_PORT1_RX_BUFFER_SIZE]
                )),
            }
        }
    }

    impl async_gcode::ByteStream for SerialPort1RxInputStream {
        type Item = Result<u8, async_gcode::Error>;

        async fn next(&mut self) -> Option<Self::Item> {
            use embedded_io_async::Read;

            let mut buff: [u8; 1] = [0; 1];
            match self.receiver.read_exact(&mut buff).await {
                Ok(_r) => {
                    hwa::trace!("read {}", buff[0] as char);
                    Some(Ok(buff[0]))
                },
                Err(_e) => None,
            }
        }

        async fn recovery_check(&mut self) {
            // Optional. Needed when io is susceptible to need reestablished or reset
        }
    }
}
#[cfg(feature = "with-serial-port-2")]
pub mod serial_port_2 {
    use printhor_hwa_common as hwa;
    use hwa::HwiContract;

    pub struct SerialPort2RxInputStream {
        receiver: embassy_stm32::usart::RingBufferedUartRx<'static>,
    }

    impl SerialPort2RxInputStream {
        pub fn new(receiver: embassy_stm32::usart::UartRx<'static, embassy_stm32::mode::Async>) -> Self {
            type BufferType = [u8; <crate::Contract as HwiContract>::SERIAL_PORT2_RX_BUFFER_SIZE];

            Self {
                receiver: receiver.into_ring_buffered(hwa::make_static_ref!(
                    "UartPort2RXRingBuff",
                    BufferType,
                    [0; <crate::Contract as HwiContract>::SERIAL_PORT2_RX_BUFFER_SIZE]
                )),
            }
        }
    }

    impl async_gcode::ByteStream for SerialPort2RxInputStream {
        type Item = Result<u8, async_gcode::Error>;

        async fn next(&mut self) -> Option<Self::Item> {
            use embedded_io_async::Read;
            let mut buff: [u8; 1] = [0; 1];
            match self.receiver.read_exact(&mut buff).await {
                Ok(_r) => {
                    hwa::trace!("read {}", buff[0] as char);
                    Some(Ok(buff[0]))
                },
                Err(_e) => None,
            }
        }

        async fn recovery_check(&mut self) {
            // Optional. Needed when io is susceptible to need reestablished or reset
        }
    }
}

#[cfg(any(feature = "with-hot-end", feature = "with-hot-bed"))]
/// ADC for the thermistors (TH1: PC1, TB1: PC0). The F1 ADC converts asynchronously: the task waits
/// for the end of the conversion (EOC interrupt, `ADC1_2`) instead of holding the CPU. The average
/// of 16 conversions, rounded.
///
/// The reference is the nominal one (3.3 V): the F103 has no factory calibration of its internal
/// reference (1.16 to 1.24 V), which would measure VDDA worse than assuming it. The resistance of
/// the thermistors does not depend on it (ratiometric)
pub mod adc {
    use printhor_hwa_common as hwa;

    /// Number of conversions averaged per sample (the F1 ADC has no hardware oversampling)
    const AVERAGED_SAMPLES: u32 = 16;

    embassy_stm32::bind_interrupts!(struct AdcIrqs {
        ADC1_2 => embassy_stm32::adc::InterruptHandler<embassy_stm32::peripherals::ADC1>;
    });

    pub struct AdcWrapper<T>
    where
        T: embassy_stm32::adc::Instance,
    {
        adc: embassy_stm32::adc::Adc<'static, T>,
    }

    impl<T> AdcWrapper<T>
    where
        T: embassy_stm32::adc::Instance,
    {
        pub fn new(adc_peripheral: embassy_stm32::Peri<'static, T>) -> Self {
            // The ADC clock is PCLK2 / 6 (`adc_pre`): 12 MHz, within the 14 MHz of the F103
            let _ = AdcIrqs;
            Self {
                adc: embassy_stm32::adc::Adc::new(adc_peripheral),
            }
        }
    }

    impl<T> hwa::traits::UnifiedAdc16 for AdcWrapper<T>
    where
        T: embassy_stm32::adc::Instance,
    {
        type VRefPin = ();
        type SamplePin = embassy_stm32::adc::AnyAdcChannel<'static, T>;

        fn read_adc(&mut self, pin: &mut Self::SamplePin) -> impl core::future::Future<Output = u16> {
            async move {
                // Long sample time: the thermistor inputs are high impedance (4.7K pull-up + RC)
                let mut sum = 0u32;
                for _ in 0..AVERAGED_SAMPLES {
                    sum += self.adc.read(pin, embassy_stm32::adc::SampleTime::CYCLES239_5).await as u32;
                }
                ((sum + AVERAGED_SAMPLES / 2) / AVERAGED_SAMPLES) as u16
            }
        }
    }
}

#[cfg(feature = "with-hot-end")]
/// A software PWM for an output without a timer channel (HEATER1 is on PC3): a task switches the
/// pin on for `duty / max` of each 100 ms period (10 Hz, as Marlin's soft PWM of the heaters: fine
/// for a heater MOSFET and its thermal inertia). The controller only stores the duty: it never
/// waits. If the firmware stops, the watchdog resets the MCU and the pin goes low
pub mod soft_pwm {
    use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
    use printhor_hwa_common as hwa;

    /// The resolution of the duty (thousandths)
    const MAX_DUTY: u32 = 1000;
    /// The period: 100 ms
    const PERIOD_US: u64 = 100_000;

    pub struct SoftPwmState {
        duty: AtomicU32,
        enabled: AtomicBool,
    }

    impl SoftPwmState {
        pub const fn new() -> Self {
            Self { duty: AtomicU32::new(0), enabled: AtomicBool::new(false) }
        }
    }

    pub struct SoftPwm {
        state: &'static SoftPwmState,
    }

    #[embassy_executor::task(pool_size = 1)]
    async fn soft_pwm_task(mut pin: embassy_stm32::gpio::Output<'static>, state: &'static SoftPwmState) -> ! {
        loop {
            let duty = match state.enabled.load(Ordering::Relaxed) {
                true => state.duty.load(Ordering::Relaxed).min(MAX_DUTY),
                false => 0,
            };
            let on_us = PERIOD_US * duty as u64 / MAX_DUTY as u64;
            if on_us > 0 {
                pin.set_high();
                embassy_time::Timer::after_micros(on_us).await;
            }
            if on_us < PERIOD_US {
                pin.set_low();
                embassy_time::Timer::after_micros(PERIOD_US - on_us).await;
            }
        }
    }

    impl SoftPwm {
        /// Spawns the task switching `pin` (low until a duty is set)
        pub fn new(spawner: embassy_executor::Spawner, pin: embassy_stm32::gpio::Output<'static>, state: &'static SoftPwmState) -> Self {
            // Should its pool be busy (more soft PWM outputs than tasks), an unrecoverable failure
            // of the start-up: the output is left low (off), the safe state of a heater or a fan
            match soft_pwm_task(pin, state) {
                Ok(token) => {
                    spawner.spawn(token);
                    hwa::debug!("Soft PWM task spawned");
                }
                Err(_) => hwa::raise_init_failure("soft PWM task"),
            }
            Self { state }
        }
    }

    impl hwa::traits::Pwm for SoftPwm {
        type Channel = ();
        type Time = u32;
        type Duty = u32;

        fn disable(&mut self, _channel: Self::Channel) {
            self.state.enabled.store(false, Ordering::Relaxed);
        }

        fn enable(&mut self, _channel: Self::Channel) {
            self.state.enabled.store(true, Ordering::Relaxed);
        }

        fn get_period(&self) -> Self::Time {
            PERIOD_US as u32
        }

        fn get_duty(&self, _channel: Self::Channel) -> Self::Duty {
            self.state.duty.load(Ordering::Relaxed)
        }

        fn get_max_duty(&self) -> Self::Duty {
            MAX_DUTY
        }

        fn set_duty(&mut self, _channel: Self::Channel, duty: Self::Duty) {
            self.state.duty.store(duty.min(MAX_DUTY), Ordering::Relaxed);
        }

        fn set_period<P>(&mut self, _period: P)
        where
            P: Into<Self::Time>,
        {
        }
    }
}

#[cfg(feature = "with-sd-card")]
/// The SD card on SDIO: CK PC12, CMD PD2, D0-D3 PC8-PC11 (the micro SD slot of the board).
///
/// The SD protocol (identification, CSD, bus width, SDSC/SDHC addressing, multi-block transfers) is
/// the one of the `sdio` crate (embassy-rs), through its `MmcBus` trait. The board provides the
/// transport ([F1SdioBus]): embassy-stm32 0.6 does not drive the SDIO of the F1 (it does not pair it
/// with its DMA channel), and the F103 SDIO has the hardware flow control broken (errata ES0340), so
/// the FIFO (32 words) is filled and drained by polling, at a bus clock low enough for the CPU to keep
/// up (`SDIO_FREQUENCY`, 2.4 MHz on 4 lines by default: a FIFO lasts ~100 us, far more than the step
/// ticker interrupt). printhor's SD stack (embedded-sdmmc) takes a blocking block device: the async
/// block device of `sdio` runs to completion (`block_on`), as the SPI adapter of the other boards
/// blocks on its bus. The card is identified on the first access and again after
/// [hwa::traits::AsyncSDBlockDevice::reset_card] (a card inserted or replaced after the boot)
pub mod sd_card {
    use aligned::{A4, Aligned};
    use block_device_driver::BlockDevice as _;
    use core::cell::RefCell;
    use embassy_futures::block_on;
    use embassy_stm32::pac;
    use embassy_time::{Duration, Instant};
    use hwa::traits::{Block, BlockCount, BlockIdx};
    use printhor_hwa_common as hwa;
    use sdio::{
        BlockReadCommand, BlockWriteCommand, BusWidth, ByteReadCommand, ByteWriteCommand, ControlCommand, MmcBus,
        MmcError, Response, ResponseLen,
    };

    /// The SDIO kernel clock: HCLK
    const SDIOCLK: u32 = 72_000_000;

    /// The pins of the SDIO, taken from the HAL so nothing else drives them
    pub type SdioPins = (
        embassy_stm32::Peri<'static, embassy_stm32::peripherals::PC8>,
        embassy_stm32::Peri<'static, embassy_stm32::peripherals::PC9>,
        embassy_stm32::Peri<'static, embassy_stm32::peripherals::PC10>,
        embassy_stm32::Peri<'static, embassy_stm32::peripherals::PC11>,
        embassy_stm32::Peri<'static, embassy_stm32::peripherals::PC12>,
        embassy_stm32::Peri<'static, embassy_stm32::peripherals::PD2>,
    );

    fn regs() -> pac::sdmmc::Sdmmc {
        pac::SDIO
    }

    /// Clears every static flag of the status register
    fn clear_flags() {
        regs().icr().write_value(pac::sdmmc::regs::Icr(0x00C0_07FF));
    }

    fn deadline(ms: u64) -> Instant {
        Instant::now() + Duration::from_millis(ms)
    }

    /// Waits for the card to release D0 (PC8): it holds it low while busy (R1b, programming a block)
    fn wait_not_busy() -> Result<(), MmcError> {
        let until = deadline(500);
        while pac::GPIOC.idr().read().idr(8) == pac::gpio::vals::Idr::LOW {
            if Instant::now() > until {
                return Err(MmcError::Busy);
            }
        }
        Ok(())
    }

    /// The transport of the SD protocol on the SDIO of the F103 (registers, polling)
    pub struct F1SdioBus {
        /// The highest data clock (`SDIO_FREQUENCY`)
        max_frequency: u32,
        _pins: SdioPins,
    }

    impl F1SdioBus {
        pub fn new(sdio: embassy_stm32::Peri<'static, embassy_stm32::peripherals::SDIO>, pins: SdioPins, max_frequency: u32) -> Self {
            let _ = sdio;
            // The pins as alternate function push-pull, 50 MHz (CK, CMD, D0-D3). The board has the
            // pull-ups of the SD lines
            cortex_m::interrupt::free(|_| {
                for n in [8usize, 9, 10, 11, 12] {
                    pac::GPIOC.cr(n / 8).modify(|w| {
                        w.set_mode(n % 8, pac::gpio::vals::Mode::OUTPUT50MHZ);
                        w.set_cnf_out(n % 8, pac::gpio::vals::CnfOut::ALT_PUSH_PULL);
                    });
                }
                pac::GPIOD.cr(0).modify(|w| {
                    w.set_mode(2, pac::gpio::vals::Mode::OUTPUT50MHZ);
                    w.set_cnf_out(2, pac::gpio::vals::CnfOut::ALT_PUSH_PULL);
                });
            });
            embassy_stm32::rcc::enable_and_reset::<embassy_stm32::peripherals::SDIO>();
            Self { max_frequency, _pins: pins }
        }

        /// SDIO_CK = SDIOCLK / (CLKDIV + 2)
        fn set_clock(width: BusWidth, hz: u32) {
            let clkdiv = SDIOCLK.div_ceil(hz.max(1)).saturating_sub(2).min(255) as u8;
            regs().clkcr().write(|w| {
                w.set_clkdiv(clkdiv);
                w.set_clken(true);
                w.set_widbus(match width {
                    BusWidth::W1 => 0,
                    BusWidth::W4 => 1,
                    BusWidth::W8 => 2,
                });
                w.set_hwfc_en(false);
            });
        }

        /// Sends a command and reads its response (`LEN` words, the most significant one last)
        fn command<R: Response>(index: u8, arg: u32) -> Result<R, MmcError> {
            let r = regs();
            clear_flags();
            r.argr().write(|w| w.set_cmdarg(arg));
            r.cmdr().write(|w| {
                w.set_cmdindex(index);
                w.set_waitresp(match R::LEN {
                    ResponseLen::Zero => 0,
                    ResponseLen::R48 => 1,
                    ResponseLen::R136 => 3,
                });
                w.set_cpsmen(true);
            });
            let until = deadline(100);
            loop {
                let star = r.star().read();
                match R::LEN {
                    ResponseLen::Zero if star.cmdsent() => break,
                    ResponseLen::Zero => {}
                    _ if star.ctimeout() => {
                        clear_flags();
                        return Err(MmcError::Timeout);
                    }
                    _ if star.cmdrend() => break,
                    // A response without a valid CRC (R3): its content is good
                    _ if star.ccrcfail() && !R::CRC => break,
                    _ if star.ccrcfail() => {
                        clear_flags();
                        return Err(MmcError::Crc);
                    }
                    _ => {}
                }
                if Instant::now() > until {
                    clear_flags();
                    return Err(MmcError::Timeout);
                }
            }
            clear_flags();
            // RESP1 holds the bits 127:96 of a long response: the crate wants them last
            let mut words = [0u32; 4];
            match R::LEN {
                ResponseLen::Zero => {}
                ResponseLen::R48 => words[0] = r.respr(0).read().cardstatus(),
                ResponseLen::R136 => {
                    for (n, word) in words.iter_mut().enumerate() {
                        *word = r.respr(3 - n).read().cardstatus();
                    }
                }
            }
            if R::BUSY {
                wait_not_busy()?;
            }
            Ok(R::from_words(&words))
        }

        /// Prepares the data path for `len` bytes in blocks of `block` bytes (`to_host`: a read)
        fn start_data(len: usize, block: usize, to_host: bool) {
            let r = regs();
            // ~1 s at the data clock
            r.dtimer().write(|w| w.set_datatime(4_000_000));
            r.dlenr().write(|w| w.set_datalength(len as u32));
            r.dctrl().write(|w| {
                w.set_dblocksize(block.trailing_zeros() as u8);
                w.set_dtdir(to_host);
                w.set_dtmode(false); // block
                w.set_dten(true);
            });
        }

        fn data_error(star: pac::sdmmc::regs::Star) -> Option<MmcError> {
            if star.dcrcfail() {
                Some(MmcError::Crc)
            } else if star.dtimeout() {
                Some(MmcError::Timeout)
            } else if star.rxoverr() || star.txunderr() {
                Some(MmcError::Io)
            } else {
                None
            }
        }

        fn read_data(buf: &mut [u8]) -> Result<(), MmcError> {
            let r = regs();
            let words = buf.len() / 4;
            let mut n = 0;
            let until = deadline(1000);
            loop {
                let star = r.star().read();
                if let Some(e) = Self::data_error(star) {
                    clear_flags();
                    return Err(e);
                }
                if star.rxdavl() && n < words {
                    buf[n * 4..n * 4 + 4].copy_from_slice(&r.fifor().read().fifodata().to_le_bytes());
                    n += 1;
                } else if n == words && star.dataend() {
                    break;
                }
                if Instant::now() > until {
                    clear_flags();
                    return Err(MmcError::Timeout);
                }
            }
            clear_flags();
            Ok(())
        }

        fn write_data(buf: &[u8]) -> Result<(), MmcError> {
            let r = regs();
            let words = buf.len() / 4;
            let mut n = 0;
            let until = deadline(1000);
            loop {
                let star = r.star().read();
                if let Some(e) = Self::data_error(star) {
                    clear_flags();
                    return Err(e);
                }
                if n < words && !star.txfifof() {
                    let w = u32::from_le_bytes([buf[n * 4], buf[n * 4 + 1], buf[n * 4 + 2], buf[n * 4 + 3]]);
                    r.fifor().write(|f| f.set_fifodata(w));
                    n += 1;
                } else if n == words && star.dataend() {
                    break;
                }
                if Instant::now() > until {
                    clear_flags();
                    return Err(MmcError::Timeout);
                }
            }
            clear_flags();
            // The card programs the blocks: busy on D0 until done
            wait_not_busy()
        }
    }

    impl MmcBus for F1SdioBus {
        async fn send_command<'a, C>(&mut self, cmd: C) -> Result<C::Resp<'a>, MmcError>
        where
            C: ControlCommand + 'a,
        {
            Self::command::<C::Resp<'a>>(cmd.index(), cmd.arg())
        }

        async fn read_blocks<'a, C>(&mut self, mut cmd: C, _auto_stop: bool) -> Result<C::Resp<'a>, MmcError>
        where
            C: BlockReadCommand + 'a,
        {
            let block = cmd.block_size().len();
            let len = block * cmd.block_count() as usize;
            // The data path waits for the data before the command starts it
            Self::start_data(len, block, true);
            let resp = Self::command::<C::Resp<'a>>(cmd.index(), cmd.arg())?;
            let buf: &mut [u8] = &mut cmd.buf()[..];
            Self::read_data(&mut buf[..len])?;
            Ok(resp)
        }

        async fn write_blocks<'a, C>(&mut self, cmd: C, _auto_stop: bool) -> Result<C::Resp<'a>, MmcError>
        where
            C: BlockWriteCommand + 'a,
        {
            let block = cmd.block_size().len();
            let len = block * cmd.block_count() as usize;
            // The command first, then the data (RM0008: writes start once the card answered)
            let resp = Self::command::<C::Resp<'a>>(cmd.index(), cmd.arg())?;
            Self::start_data(len, block, false);
            let buf: &[u8] = &cmd.buf()[..];
            Self::write_data(&buf[..len])?;
            Ok(resp)
        }

        async fn read_bytes<'a, C>(&mut self, _cmd: C) -> Result<C::Resp<'a>, MmcError>
        where
            C: ByteReadCommand + 'a,
        {
            Err(MmcError::Unsupported)
        }

        async fn write_bytes<'a, C>(&mut self, _cmd: C) -> Result<C::Resp<'a>, MmcError>
        where
            C: ByteWriteCommand + 'a,
        {
            Err(MmcError::Unsupported)
        }

        async fn init_idle(&mut self, hz: u32) -> Result<(), MmcError> {
            regs().power().write(|w| w.set_pwrctrl(0b11));
            Self::set_clock(BusWidth::W1, hz);
            // 74 clocks of the card power up (185 us at 400 kHz)
            embassy_time::Timer::after_millis(1).await;
            Ok(())
        }

        fn set_bus(&mut self, width: BusWidth, hz: u32) -> Result<(), MmcError> {
            Self::set_clock(width, hz.min(self.max_frequency));
            Ok(())
        }

        fn supports_bus_width(&self) -> BusWidth {
            BusWidth::W4
        }

        fn supports_frequency(&self) -> u32 {
            self.max_frequency
        }
    }

    type Device = sdio::DefaultBlockDevice<sdio::sd::Card, F1SdioBus, embassy_time::Delay>;

    struct State {
        device: Device,
        ready: bool,
        /// An access failed (see `AsyncSDBlockDevice::take_fault`)
        fault: bool,
        /// The accesses are refused (see `AsyncSDBlockDevice::set_offline`)
        offline: bool,
        frequency: u32,
    }

    /// The SD card on SDIO, as printhor's (blocking) block device
    pub struct SdioCard {
        state: RefCell<State>,
    }

    impl SdioCard {
        /// `frequency`: the bus clock of the data transfers (the identification runs at 400 kHz)
        pub fn new(sdio: embassy_stm32::Peri<'static, embassy_stm32::peripherals::SDIO>, pins: SdioPins, frequency: u32) -> Self {
            let bus = F1SdioBus::new(sdio, pins, frequency);
            Self {
                state: RefCell::new(State { device: Device::new_uninit(bus, embassy_time::Delay), ready: false, fault: false, offline: false, frequency }),
            }
        }

        /// Identifies the card when it is not yet. Refused while offline (not noted as a fault)
        fn ensure_ready(state: &mut State) -> Result<(), MmcError> {
            if state.offline {
                return Err(MmcError::Other);
            }
            if !state.ready {
                let frequency = state.frequency;
                if let Err(e) = block_on(state.device.reacquire(frequency)) {
                    hwa::warn!("SD card (SDIO): not ready");
                    state.fault = true;
                    regs().power().write(|w| w.set_pwrctrl(0));
                    return Err(e);
                }
                hwa::info!("SD card (SDIO): ready at {} Hz", state.device.freq());
                state.ready = true;
            }
            Ok(())
        }
    }

    impl hwa::traits::SDBlockDevice for SdioCard {
        type Error = MmcError;

        fn read(&self, blocks: &mut [Block], start_block_idx: BlockIdx) -> Result<(), Self::Error> {
            let mut state = self.state.borrow_mut();
            Self::ensure_ready(&mut state)?;
            let mut buf: [Aligned<A4, [u8; 512]>; 1] = [Aligned([0; 512])];
            for (i, block) in blocks.iter_mut().enumerate() {
                if let Err(e) = block_on(state.device.read(start_block_idx.0 + i as u32, &mut buf)) {
                    // The card may have been taken out: identified again on the next access
                    state.ready = false;
                    state.fault = true;
                    return Err(e);
                }
                block.contents.copy_from_slice(&buf[0][..]);
            }
            Ok(())
        }

        fn write(&self, blocks: &[Block], start_block_idx: BlockIdx) -> Result<(), Self::Error> {
            let mut state = self.state.borrow_mut();
            Self::ensure_ready(&mut state)?;
            let mut buf: [Aligned<A4, [u8; 512]>; 1] = [Aligned([0; 512])];
            for (i, block) in blocks.iter().enumerate() {
                buf[0].copy_from_slice(&block.contents);
                if let Err(e) = block_on(state.device.write(start_block_idx.0 + i as u32, &buf)) {
                    state.ready = false;
                    state.fault = true;
                    return Err(e);
                }
            }
            Ok(())
        }

        fn num_blocks(&self) -> Result<BlockCount, Self::Error> {
            let mut state = self.state.borrow_mut();
            Self::ensure_ready(&mut state)?;
            let bytes = block_on(state.device.size())?;
            Ok(BlockCount((bytes / 512) as u32))
        }
    }

    impl hwa::traits::AsyncSDBlockDevice for SdioCard {
        /// The SDIO bus is the card's own: nothing to lock
        type Lock = ();

        fn do_lock(&self) -> impl core::future::Future<Output = Option<Self::Lock>> + use<> {
            core::future::ready(Some(()))
        }

        fn do_hold(&self, _lock: Self::Lock) -> Result<(), ()> {
            Ok(())
        }

        fn do_release(&self) -> Result<(), ()> {
            Ok(())
        }

        fn reset_card(&mut self) {
            self.state.borrow_mut().ready = false;
        }

        fn take_fault(&mut self) -> bool {
            core::mem::take(&mut self.state.borrow_mut().fault)
        }

        fn set_offline(&mut self, offline: bool) {
            self.state.borrow_mut().offline = offline;
        }
    }
}
